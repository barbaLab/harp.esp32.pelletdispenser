#include "pd_detector.h"
#include "pd_detector_model.h"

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

// TFLite Micro
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

// ---------------------------------------------------------------------------
// Camera hardware config  (AI-Thinker ESP32-CAM)
// ---------------------------------------------------------------------------
namespace {

constexpr char kTag[] = "pd_detector";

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
  .fb_location    = esp_psram_is_initialized() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
  .grab_mode       = CAMERA_GRAB_LATEST,

  .sccb_i2c_port  = 0
};

// ---------- TFLite ----------
constexpr int kTensorArenaSize = 50 * 1024;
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

// Capture two frames (first frame is often stale — hardware quirk)
bool capture_frame(uint8_t*& out, size_t& out_size, uint16_t& w, uint16_t& h)
{
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { ESP_LOGE(kTag, "frame grab #1 failed"); return false; }
    esp_camera_fb_return(fb);

    fb = esp_camera_fb_get();
    if (!fb) { ESP_LOGE(kTag, "frame grab #2 failed"); return false; }

    w = static_cast<uint16_t>(fb->width);
    h = static_cast<uint16_t>(fb->height);
    out_size = static_cast<size_t>(w) * h;

    out = new (std::nothrow) uint8_t[out_size];
    if (!out) {
        esp_camera_fb_return(fb);
        ESP_LOGE(kTag, "frame alloc failed");
        return false;
    }
    memcpy(out, fb->buf, out_size);
    esp_camera_fb_return(fb);
    return true;
}

// Background subtraction — absolute pixel difference thresholded to 0
uint8_t* subtract_background(const uint8_t* img, const uint8_t* bg, size_t sz, uint8_t thr)
{
    if (!img || !bg) return nullptr;
    uint8_t* out = new (std::nothrow) uint8_t[sz];
    if (!out) return nullptr;
    for (size_t i = 0; i < sz; ++i) {
        const uint8_t d = (img[i] > bg[i]) ? (img[i] - bg[i]) : (bg[i] - img[i]);
        out[i] = (d > thr) ? d : 0;
    }
    return out;
}

// Weighted centroid (intensity-weighted centre of mass)
std::array<uint16_t, 2> compute_centroid(
    const uint8_t* t, size_t /*sz*/, uint16_t w, uint16_t h)
{
    uint64_t sx = 0, sy = 0, sw = 0;
    for (uint16_t y = 0; y < h; ++y)
        for (uint16_t x = 0; x < w; ++x) {
            const uint8_t v = t[static_cast<size_t>(y) * w + x];
            sx += static_cast<uint64_t>(x) * v;
            sy += static_cast<uint64_t>(y) * v;
            sw += v;
        }
    if (sw == 0)
        return {static_cast<uint16_t>(w / 2), static_cast<uint16_t>(h / 2)};
    return {static_cast<uint16_t>(sx / sw), static_cast<uint16_t>(sy / sw)};
}

// Crop a square ROI centred at (cx, cy) from the source image
uint8_t* crop_roi(const uint8_t* src, uint16_t sw, uint16_t sh,
                  const std::array<uint16_t, 2>& c, int roi)
{
    if (!src || sw == 0 || sh == 0) return nullptr;
    uint8_t* out = new (std::nothrow) uint8_t[roi * roi];
    if (!out) return nullptr;
    const int32_t half = roi / 2;
    for (int y = 0; y < roi; ++y) {
        int32_t sy = static_cast<int32_t>(c[1]) + y - half;
        if (sy < 0 || sy >= sh) {
            // out-of-bounds, return nullptr to indicate ROI unavailable
            // fallback to previous centroid if available
            return nullptr;
        }
        for (int x = 0; x < roi; ++x) {
            int32_t sx = static_cast<int32_t>(c[0]) + x - half;
            if (sx < 0 || sx >= sw) {
                // out-of-bounds, return nullptr to indicate ROI unavailable
                // fallback to previous centroid if available
                return nullptr;
            }
            out[y * roi + x] = src[static_cast<size_t>(sy) * sw + sx];
        }
    }
    return out;
}


} // anonymous namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
namespace Detector {

void init()
{
    // Camera
    esp_err_t err = esp_camera_init(&CAMERA_CONFIG);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "camera init failed: 0x%x", err);
        return;
    }
    else{
        ESP_LOGI(kTag, "camera init ok");
    }


    // log memory stats after camera init, to help with debugging OOM issues
    ESP_LOGI(kTag, "Free DRAM: %u, largest DRAM block: %u",
             heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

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
        // delete g_interp;
        // g_interp = nullptr;
        // release_buffers();
        return;
    }

    ESP_LOGI(kTag, "arena used = %d", g_interp->arena_used_bytes());

    g_input_tensor  = g_interp->input(0);
    g_output_tensor = g_interp->output(0);

    ESP_LOGI(kTag, "Detector ready (model %u B, arena %d B)",
             static_cast<unsigned>(detectorModelLen), kTensorArenaSize);
}

bool capture_background()
{
    delete[] g_bg_buf;
    g_bg_buf = nullptr; g_bg_size = 0; g_has_background = false;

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

PelletState run_detection(float& confidence)
{
    confidence = 0.0f;
    if (!g_interp || !g_input_tensor || !g_output_tensor)
    {
        ESP_LOGE(kTag, "TFLite interpreter not initialized");
        return PelletState::Unknown;
    }

    // --- capture image ---
    delete[] g_image_buf; g_image_buf = nullptr; g_image_size = 0;
    if (!capture_frame(g_image_buf, g_image_size, g_image_w, g_image_h))
        return PelletState::Unknown;

    // --- build ROI ---
    delete[] g_roi_buf; g_roi_buf = nullptr; g_roi_size = 0;

    if (g_has_background) {
        uint8_t* fg = subtract_background(g_image_buf, g_bg_buf, g_image_size, kBgDiffThreshold);
        if (fg) {
            const auto c = compute_centroid(fg, g_image_size, g_image_w, g_image_h);
            g_prev_centroid = c; g_has_prev_centroid = true;
            g_roi_buf  = crop_roi(g_image_buf, g_image_w, g_image_h, c, kRoiSize);
            g_roi_size = g_roi_buf ? (kRoiSize * kRoiSize) : 0;
            delete[] fg;
        }
    }

    if (!g_roi_buf && g_has_prev_centroid) {
        g_roi_buf  = crop_roi(g_image_buf, g_image_w, g_image_h, g_prev_centroid, kRoiSize);
        g_roi_size = g_roi_buf ? (kRoiSize * kRoiSize) : 0;
    }

    if (!g_roi_buf || g_roi_size == 0) {
        ESP_LOGW(kTag, "ROI unavailable, skipping inference");
        return PelletState::Unknown;
    }

    // --- run inference ---
    if (!g_input_tensor || !g_output_tensor || !g_interp) {
        ESP_LOGE(kTag, "TFLite not initialised");
        return PelletState::Unknown;
    }

    const size_t expected = tensor_element_count(g_input_tensor);
    if (g_roi_size < expected) {
        ESP_LOGE(kTag, "ROI too small: %u < %u", (unsigned)g_roi_size, (unsigned)expected);
        return PelletState::Unknown;
    }

    // quantise uint8 → int8 (shift by 128)
    for (size_t i = 0; i < expected; ++i)
        g_input_tensor->data.int8[i] = static_cast<int8_t>(static_cast<int>(g_roi_buf[i]) - 128);

    const uint64_t t0 = static_cast<uint64_t>(esp_timer_get_time());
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

    ESP_LOGI(kTag, "pellet_state=%u conf=%.4f", static_cast<uint8_t>(state), confidence);
    return state;
}

void release_buffers()
{
    delete[] g_image_buf; g_image_buf = nullptr; g_image_size = 0;
    delete[] g_bg_buf;    g_bg_buf    = nullptr; g_bg_size    = 0; g_has_background = false;
    delete[] g_roi_buf;   g_roi_buf   = nullptr; g_roi_size   = 0;
    g_has_prev_centroid = false;
}

} // namespace Detector
