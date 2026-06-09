#include "app_detector.h"
#include "pd_detector.h"

#include "esp_log.h"

namespace DetectorAppRegs
{
    using enum reg_type_t;

    namespace {
        constexpr char kTag[] = "app_detector";

        constexpr uint8_t kDefaultDetectCmd    = 0;
        constexpr uint8_t kDefaultPelletState  = static_cast<uint8_t>(Detector::PelletState::Unknown);
        constexpr float   kDefaultConfidence   = 0.0f;
        constexpr uint8_t kDefaultBgCapture    = 0;
        constexpr uint8_t kDefaultAutoDetect   = 0;

        bool is_valid_u8_write(msg_t& msg)
        {
            return msg.header.payload_type == reg_type_t::U8
                && msg.header.payload_length() == 1;
        }

        void send_write_error(uint8_t address)
        {
            HarpCore::send_harp_reply(WRITE_ERROR, address);
        }

        // True when a detection has been requested and is pending execution
        volatile bool g_detect_pending = false;
    } // anonymous

    // Register storage
    RegValues values {
        .R_DETECT_CMD     = kDefaultDetectCmd,
        .R_PELLET_STATE   = kDefaultPelletState,
        .R_CONFIDENCE     = kDefaultConfidence,
        .R_BG_CAPTURE_CMD = kDefaultBgCapture,
        .R_AUTO_DETECT    = kDefaultAutoDetect,
    };

    RegSpecs specs[REGISTER_COUNT] = {
        {(uint8_t*)&values.R_DETECT_CMD,     sizeof(values.R_DETECT_CMD),     U8   },
        {(uint8_t*)&values.R_PELLET_STATE,   sizeof(values.R_PELLET_STATE),   U8   },
        {(uint8_t*)&values.R_CONFIDENCE,     sizeof(values.R_CONFIDENCE),     Float},
        {(uint8_t*)&values.R_BG_CAPTURE_CMD, sizeof(values.R_BG_CAPTURE_CMD), U8   },
        {(uint8_t*)&values.R_AUTO_DETECT,    sizeof(values.R_AUTO_DETECT),    U8   },
    };

    RegFnPair functions[REGISTER_COUNT] = {
        {&HarpCore::read_reg_generic, &write_detect_cmd    },
        {&HarpCore::read_reg_generic, &write_pellet_state  },
        {&HarpCore::read_reg_generic, &write_confidence    },
        {&HarpCore::read_reg_generic, &write_bg_capture_cmd},
        {&HarpCore::read_reg_generic, &write_auto_detect   },
    };

    // -----------------------------------------------------------------------
    void reset()
    {
        values.R_DETECT_CMD     = kDefaultDetectCmd;
        values.R_PELLET_STATE   = kDefaultPelletState;
        values.R_CONFIDENCE     = kDefaultConfidence;
        values.R_BG_CAPTURE_CMD = kDefaultBgCapture;
        values.R_AUTO_DETECT    = kDefaultAutoDetect;

        g_detect_pending = false;
        Detector::release_buffers();
    }

    // -----------------------------------------------------------------------
    void run_detection_now()
    {
        float conf = 0.0f;
        const Detector::PelletState state = Detector::run_detection(conf);

        values.R_PELLET_STATE = static_cast<uint8_t>(state);
        values.R_CONFIDENCE   = conf;
        values.R_DETECT_CMD   = 0;

        // Emit unsolicited READ events so the host receives the new values
        HarpCore::send_harp_reply(READ, PELLET_STATE);
        HarpCore::send_harp_reply(READ, CONFIDENCE);

        ESP_LOGI(kTag, "detection done: state=%u conf=%.4f",
                 static_cast<unsigned>(state), conf);
    }

    void on_dispense_complete()
    {
        if (values.R_AUTO_DETECT != 0)
        {
            ESP_LOGI(kTag, "auto-detect triggered after dispense");
            g_detect_pending = true;
        }
    }

    // -----------------------------------------------------------------------
    void update()
    {
        if (g_detect_pending)
        {
            g_detect_pending = false;
            run_detection_now();
        }
    }

    // -----------------------------------------------------------------------
    void write_detect_cmd(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t cmd = *reinterpret_cast<uint8_t*>(msg.payload);
        if (cmd != 1)  { send_write_error(msg.header.address); return; }

        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);

        // Schedule detection for the next update() call to keep the write
        // handler non-blocking (camera + inference can take ~200 ms)
        g_detect_pending = true;
    }

    void write_pellet_state(msg_t& msg)
    {
        send_write_error(msg.header.address);
    }

    void write_confidence(msg_t& msg)
    {
        send_write_error(msg.header.address);
    }

    void write_bg_capture_cmd(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t cmd = *reinterpret_cast<uint8_t*>(msg.payload);
        if (cmd != 1)  { send_write_error(msg.header.address); return; }

        const bool ok = Detector::capture_background();
        if (!ok) { send_write_error(msg.header.address); return; }

        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void write_auto_detect(msg_t& msg)
    {
        if (!is_valid_u8_write(msg)) { send_write_error(msg.header.address); return; }

        const uint8_t v = *reinterpret_cast<uint8_t*>(msg.payload);
        if (v > 1) { send_write_error(msg.header.address); return; }

        HarpCore::copy_msg_payload_to_register(msg);
        HarpCore::send_harp_reply(WRITE, msg.header.address);
    }

    void read_detect_cmd    (uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_pellet_state  (uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_confidence    (uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_bg_capture_cmd(uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }
    void read_auto_detect   (uint8_t address)
    {
        HarpCApp::read_reg_generic(address);
    }

}
