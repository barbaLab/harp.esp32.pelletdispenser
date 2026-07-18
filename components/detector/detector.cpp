#include "detector.h"
#include "detector_model.h"

#include <cstring>
#include <cmath>
#include <array>
#include <limits>
#include <vector>
#include <new>

#include "esp_camera.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_psram.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"


// TFLite Micro
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

// ---------------------------------------------------------------------------
// Camera hardware config  (AI-Thinker ESP32-CAM)
// ---------------------------------------------------------------------------
namespace {

constexpr char kTag[] = "detector";

// ---------- Camera ----------
static const camera_config_t CAMERA_CONFIG = {
  .pin_pwdn       = 32,
  .pin_reset      = -1,
  .pin_xclk       = 0,
  .pin_sscb_sda   = 26,
  .pin_sscb_scl   = 27,

  .pin_d7         = 35,
  .pin_d6         = 34,
  .pin_d5         = 39,
  .pin_d4         = 36,
  .pin_d3         = 21,
  .pin_d2         = 19,
  .pin_d1         = 18,
  .pin_d0         = 5,
  .pin_vsync      = 25,
  .pin_href       = 23,
  .pin_pclk       = 22,

  .xclk_freq_hz   = 20000000,
  .ledc_timer     = LEDC_TIMER_0,
  .ledc_channel   = LEDC_CHANNEL_0,

  .pixel_format   = PIXFORMAT_GRAYSCALE,
  .frame_size     = FRAMESIZE_QQVGA,

  .jpeg_quality  = 12, 
  .fb_count       = 1,
  .fb_location    = esp_psram_is_initialized() ? CAMERA_FB_IN_DRAM : CAMERA_FB_IN_PSRAM,
  .grab_mode       = CAMERA_GRAB_LATEST,

  .sccb_i2c_port  = 0
};

// ---------- TFLite ----------
constexpr int kTensorArenaSize = 40 * 1024;
constexpr size_t kRoiSize = 48;
constexpr uint8_t kBgDiffThreshold = 100;

uint8_t* g_tensor_arena    = nullptr;

static tflite::MicroMutableOpResolver<10> g_ops_resolver;
const tflite::Model*   g_model       = nullptr;
tflite::MicroInterpreter* g_interp   = nullptr;
TfLiteTensor* g_input_tensor         = nullptr;
TfLiteTensor* g_output_tensor        = nullptr;

// ---------- Image buffers ----------
uint8_t* g_image_buf      = nullptr;
size_t   g_image_size     = 0;
uint16_t g_image_w        = 0;
uint16_t g_image_h        = 0;

uint8_t* g_bg_buf         = nullptr;
size_t   g_bg_size        = 0;
bool     g_has_background = false;

uint8_t* g_roi_buf        = nullptr;
size_t   g_roi_size       = 0;

std::array<uint16_t, 2> g_prev_centroid = {0, 0};
bool g_has_prev_centroid = false;

// ---------------------------------------------------------------------------
// Internal helpers  (ported directly from test firmware)
// ---------------------------------------------------------------------------

uint8_t* alloc_8bit_buffer(size_t size, bool in_psram = true)
{
    if (size == 0) return nullptr;
    uint8_t* p = nullptr;
    if (in_psram && esp_psram_is_initialized()) {
        p = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (p) return p;
    }
    return static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

void free_8bit_buffer(uint8_t*& p)
{
    if (p) {
        heap_caps_free(p);
        p = nullptr;
    }
}

void log_heap(const char* where)
{
    ESP_LOGD(kTag,
        "%s: heap free=%u max=%u psram free=%u psram max=%u",
        where,
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
        heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
}

bool alloc_tflite_buffers()
{

    uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;

    if (!esp_psram_is_initialized())
    {
        ESP_LOGE(kTag, "PSRAM not available");
        return false;
    }

    g_tensor_arena = static_cast<uint8_t *>(heap_caps_malloc(kTensorArenaSize, caps));

    if (g_tensor_arena)
    {
        // No need to copy model data since it's already in the model buffer
        ESP_LOGI(kTag, "Tensor arena allocated in PSRAM, size=%d", kTensorArenaSize);
        return true;
    }

    if (g_tensor_arena)
        heap_caps_free(g_tensor_arena);
    g_tensor_arena = nullptr;
    ESP_LOGE(kTag, "PSRAM arena allocation failed");
    return false;
}

size_t tensor_element_count(const TfLiteTensor* t)
{
    if (!t || !t->dims || t->dims->size <= 0) return 0;
    size_t n = 1;
    for (int i = 0; i < t->dims->size; ++i)
        n *= static_cast<size_t>(t->dims->data[i]);
    return n;
}

bool ensure_image_buffer(uint8_t*& buf, size_t& buf_size, size_t size)
{
    if (buf && buf_size == size) return true;

    free_8bit_buffer(buf);
    // FIXME: allocation in IRAM fails.
    buf = alloc_8bit_buffer(size, true);
    if (!buf) {
        buf_size = 0;
        return false;
    }

    buf_size = size;
    return true;
}

// FIXME: Capture two frames (first frame is often stale — hardware quirk)
bool capture_frame(uint8_t*& out, size_t& out_size, uint16_t& w, uint16_t& h)
{
camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(kTag, "frame grab #1 failed");
        return false;
    }
    esp_camera_fb_return(fb);

    // Eventually we can skip this if the first frame is acceptable
    fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(kTag, "frame grab #2 failed");
        return false;
    }

    w = static_cast<uint16_t>(fb->width);
    h = static_cast<uint16_t>(fb->height);
    out_size = static_cast<size_t>(w) * h;

    if (!ensure_image_buffer(g_image_buf, g_image_size, out_size))
    {
        esp_camera_fb_return(fb);
        ESP_LOGE(kTag, "frame alloc failed");
        return false;
    }
    memcpy(g_image_buf, fb->buf, out_size);
    esp_camera_fb_return(fb);

    out = g_image_buf;
    out_size = g_image_size;
    return true;
}

bool fill_input_tensor_from_roi(TfLiteTensor* input, const uint8_t* src, uint16_t sw, uint16_t sh, const std::array<uint16_t, 2>& c, int roi)
{
    if (!input || !src || sw == 0 || sh == 0) return false;
    if (input->type != kTfLiteInt8) return false;

    const int32_t half = roi / 2;

    for (int y = 0; y < roi; ++y) {
        const int32_t sy = static_cast<int32_t>(c[1]) + y - half;
        if (sy < 0 || sy >= sh) return false;

        for (int x = 0; x < roi; ++x) {
            const int32_t sx = static_cast<int32_t>(c[0]) + x - half;
            if (sx < 0 || sx >= sw) return false;

            const uint8_t px = src[static_cast<size_t>(sy) * sw + sx];
            input->data.int8[y * roi + x] =
                static_cast<int8_t>(static_cast<int>(px) - 128);
        }
    }

    return true;
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
namespace Detector {

void init()
{
    log_heap("init:start");

    // Camera
    esp_err_t err = esp_camera_init(&CAMERA_CONFIG);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "camera init failed: 0x%x", err);
        return;
    }
    else if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(kTag, "Camera already initialized");
    }
    else{
        ESP_LOGI(kTag, "camera init ok");
    }

    // TFLite
    if (!alloc_tflite_buffers()) {
        ESP_LOGE(kTag, "TFLite buffer alloc failed");
        return;
    }

    g_model = tflite::GetModel(detectorModel);
    if (!g_model || g_model->version() != TFLITE_SCHEMA_VERSION) {
        ESP_LOGE(kTag, "model schema mismatch");
        return;
    }
    ESP_LOGD(kTag, "model loaded, size=%u bytes", static_cast<unsigned>(detectorModelLen));

    // Note: the model only uses a subset of operators, so we only need to register those.
    g_ops_resolver.AddDepthwiseConv2D();
    g_ops_resolver.AddConv2D();
    g_ops_resolver.AddMean();
    g_ops_resolver.AddFullyConnected();
    g_ops_resolver.AddSoftmax();
    g_ops_resolver.AddReshape();
    g_ops_resolver.AddAveragePool2D();
    g_ops_resolver.AddMaxPool2D();
    g_ops_resolver.AddQuantize();
    g_ops_resolver.AddDequantize();

    g_interp = new (std::nothrow) tflite::MicroInterpreter(
        g_model, g_ops_resolver, g_tensor_arena, kTensorArenaSize);
    if (!g_interp)
    {
        ESP_LOGE(kTag, "MicroInterpreter allocation failed");
        release_buffers();
        return;
    }
    ESP_LOGD(kTag, "MicroInterpreter created");

    TfLiteStatus alloc = g_interp->AllocateTensors();
    if (alloc != kTfLiteOk)
    {
        ESP_LOGE(kTag, "AllocateTensors() failed");
        delete g_interp;
        g_interp = nullptr;
        release_buffers();
        return;
    }

    ESP_LOGI(kTag, "arena used = %d", g_interp->arena_used_bytes());

    g_input_tensor  = g_interp->input(0);
    g_output_tensor = g_interp->output(0);
    if (!g_input_tensor || !g_output_tensor) {
        ESP_LOGE(kTag, "Missing tensors");
        release_buffers();
        return;
    }

    ESP_LOGI(kTag, "Detector ready. input type=%d dims=%d,%d,%d,%d output type=%d bytes=%d",
             g_input_tensor->type,
             g_input_tensor->dims->data[0], g_input_tensor->dims->data[1],
             g_input_tensor->dims->data[2], g_input_tensor->dims->data[3],
             g_output_tensor->type, g_output_tensor->bytes);
    log_heap("init:end");
}

bool capture_background()
{
    g_has_background = false;

    uint16_t w = 0, h = 0;
    if (!capture_frame(g_bg_buf, g_bg_size, w, h)) return false;

    g_has_background = true;
    ESP_LOGI(kTag, "background captured (%u×%u)", w, h);
    return true;
}

bool has_background()
{
    return g_has_background;
}

std::array<uint16_t, 2> compute_centroid_from_diff(const uint8_t *img, const uint8_t *bg, uint16_t w, uint16_t h, uint8_t thr)
{
    uint64_t sx = 0, sy = 0, sw = 0;

    for (uint16_t y = 0; y < h; ++y) {
        const size_t row = static_cast<size_t>(y) * w;
        for (uint16_t x = 0; x < w; ++x) {
            const uint8_t a = img[row + x];
            const uint8_t b = bg[row + x];
            const uint8_t d = (a > b) ? (a - b) : (b - a);
            if (d > thr) {
                sx += static_cast<uint64_t>(x) * d;
                sy += static_cast<uint64_t>(y) * d;
                sw += d;
            }
        }
    }

    if (sw == 0) {
        return { static_cast<uint16_t>(w / 2), static_cast<uint16_t>(h / 2) };
    }

    return {
        static_cast<uint16_t>(sx / sw),
        static_cast<uint16_t>(sy / sw)
    };
}

PelletState run_detection(float& confidence)
{
    const uint64_t t0_full = static_cast<uint64_t>(esp_timer_get_time());
    ESP_LOGI(kTag, "starting pellet detection...");

    confidence = 0.0f;

    if (!g_interp || !g_input_tensor || !g_output_tensor){
        ESP_LOGE(kTag, "TFLite interpreter not initialized");
        return PelletState::Unknown;
    }

    // --- capture image ---
    if (!capture_frame(g_image_buf, g_image_size, g_image_w, g_image_h))
        return PelletState::Unknown;
    log_heap("after frame captured");
    
    // --- build ROI ---
    std::array<uint16_t, 2> c = { static_cast<uint16_t>(g_image_w / 2),
                                static_cast<uint16_t>(g_image_h / 2) };

    bool have_centroid = false;
    if (g_has_background && g_bg_buf && g_bg_size == g_image_size) {
        c = compute_centroid_from_diff(
            g_image_buf, g_bg_buf, g_image_w, g_image_h, kBgDiffThreshold);
        g_prev_centroid = c;
        g_has_prev_centroid = true;
        have_centroid = true;
    } else if (g_has_prev_centroid) {
        c = g_prev_centroid;
        have_centroid = true;
    }

    if (have_centroid && !fill_input_tensor_from_roi(g_input_tensor, g_image_buf, g_image_w, g_image_h, c, kRoiSize)) {
        if (g_has_prev_centroid &&
            (c[0] != g_prev_centroid[0] || c[1] != g_prev_centroid[1])) {
            if (!fill_input_tensor_from_roi(g_input_tensor, g_image_buf, g_image_w, g_image_h, g_prev_centroid, kRoiSize)) {
                ESP_LOGW(kTag, "ROI unavailable, skipping inference");
                return PelletState::Unknown;
            }
        } else {
            ESP_LOGW(kTag, "ROI unavailable, skipping inference");
            return PelletState::Unknown;
        }
    }

    // --- run inference ---
    #if LOG_LOCAL_LEVEL >= ESP_LOG_DEBUG
    const uint64_t t0 = static_cast<uint64_t>(esp_timer_get_time());
    #endif
    if (g_interp->Invoke() != kTfLiteOk) {
        ESP_LOGE(kTag, "inference failed");
        return PelletState::Unknown;
    }
    ESP_LOGD(kTag, "inference %.2f ms", (esp_timer_get_time() - t0) / 1000.0f);

    // argmax over output
    const size_t out_elems = tensor_element_count(g_output_tensor);
    const float scale = g_output_tensor->params.scale;
    const int32_t zp  = g_output_tensor->params.zero_point;

    int8_t best_val = std::numeric_limits<int8_t>::min();
    size_t best_idx = 0;
    for (size_t i = 0; i < out_elems; ++i)
        if (g_output_tensor->data.int8[i] > best_val) {
            best_val = g_output_tensor->data.int8[i];
            best_idx = i;
        }

    confidence = (static_cast<float>(best_val) - static_cast<float>(zp)) * scale;

    PelletState state;
    switch (best_idx) {
        case 0:  state = PelletState::Invalid;         break;
        case 1:  state = PelletState::MultiplePellets; break;
        case 2:  state = PelletState::NoPellet;        break;
        case 3:  state = PelletState::SinglePellet;    break;
        default: state = PelletState::Unknown;         break;
    }

    ESP_LOGI(kTag, "pellet_state=%u conf=%.4f, compute_time=%.2f ms", static_cast<uint8_t>(state), confidence, (esp_timer_get_time() - t0_full) / 1000.0f);
    return state;
}

void release_buffers()
{
    free_8bit_buffer(g_image_buf); g_image_buf = nullptr; g_image_size = 0;
    free_8bit_buffer(g_bg_buf);    g_bg_buf    = nullptr; g_bg_size    = 0; g_has_background = false;
    free_8bit_buffer(g_roi_buf);   g_roi_buf   = nullptr; g_roi_size   = 0;
    g_has_prev_centroid = false;

    // delete g_interp;      g_interp = nullptr;
    // g_input_tensor = nullptr;
    // g_output_tensor = nullptr;

    // if (g_tensor_arena) {
    //     heap_caps_free(g_tensor_arena);
    //     g_tensor_arena = nullptr;
    // }

    // g_model = nullptr;
}

void clear_background()
{
    free_8bit_buffer(g_bg_buf); g_bg_buf = nullptr; g_bg_size = 0; g_has_background = false;
    ESP_LOGD(kTag, "background cleared");
} 
}// namespace Detector
