#include <Arduino.h>
#include <USB.h>
#include "esp_camera.h"
#include "tusb.h"

// XIAO ESP32S3 Sense camera pins.
static constexpr int CAM_XCLK = 10;
static constexpr int CAM_SIOD = 40;
static constexpr int CAM_SIOC = 39;
static constexpr int CAM_Y9 = 48;
static constexpr int CAM_Y8 = 11;
static constexpr int CAM_Y7 = 12;
static constexpr int CAM_Y6 = 14;
static constexpr int CAM_Y5 = 16;
static constexpr int CAM_Y4 = 18;
static constexpr int CAM_Y3 = 17;
static constexpr int CAM_Y2 = 15;
static constexpr int CAM_VSYNC = 38;
static constexpr int CAM_HREF = 47;
static constexpr int CAM_PCLK = 13;

// Full-speed USB on ESP32-S3 is bandwidth-limited. 160x120 is broadly accepted
// by UVC host apps; use strong JPEG compression to keep frame transfer small.
static constexpr uint16_t FRAME_WIDTH = 160;
static constexpr uint16_t FRAME_HEIGHT = 120;
static constexpr uint8_t FRAME_RATE = 30;
static constexpr uint32_t FRAME_INTERVAL_100NS = 10000000UL / FRAME_RATE;
static constexpr int JPEG_QUALITY = 63;  // Larger value means lower quality and smaller files.
static constexpr size_t MAX_JPEG_FRAME_SIZE = 32 * 1024;

static camera_fb_t *g_active_frame = nullptr;
static volatile bool g_usb_tx_busy = false;
static uint32_t g_frame_interval_ms = 1000 / FRAME_RATE;
static uint32_t g_last_frame_ms = 0;

static bool initCamera() {
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_Y2;
  config.pin_d1 = CAM_Y3;
  config.pin_d2 = CAM_Y4;
  config.pin_d3 = CAM_Y5;
  config.pin_d4 = CAM_Y6;
  config.pin_d5 = CAM_Y7;
  config.pin_d6 = CAM_Y8;
  config.pin_d7 = CAM_Y9;
  config.pin_xclk = CAM_XCLK;
  config.pin_pclk = CAM_PCLK;
  config.pin_vsync = CAM_VSYNC;
  config.pin_href = CAM_HREF;
  config.pin_sccb_sda = CAM_SIOD;
  config.pin_sccb_scl = CAM_SIOC;
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_QQVGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = psramFound() ? 3 : 1;
  config.jpeg_quality = JPEG_QUALITY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    log_e("Camera init failed: 0x%x", err);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
    sensor->set_pixformat(sensor, PIXFORMAT_JPEG);
    sensor->set_quality(sensor, JPEG_QUALITY);
    sensor->set_whitebal(sensor, 0);
    sensor->set_awb_gain(sensor, 0);
    sensor->set_wb_mode(sensor, 0);
    sensor->set_vflip(sensor, 1);
    sensor->set_hmirror(sensor, 0);
  }

  return true;
}

// ---------------------------------------------------------------------------
// TinyUSB UVC descriptors
// ---------------------------------------------------------------------------

enum {
  STRID_LANGID = 0,
  STRID_MANUFACTURER,
  STRID_PRODUCT,
  STRID_SERIAL,
  STRID_UVC_CONTROL,
  STRID_UVC_STREAMING,
};

enum {
  ITF_NUM_VIDEO_CONTROL = 0,
  ITF_NUM_VIDEO_STREAMING,
  ITF_NUM_TOTAL,
};

static constexpr uint8_t EPNUM_VIDEO_IN = 0x81;
static constexpr uint16_t UVC_EP_SIZE = 64;
static constexpr uint32_t UVC_CLOCK_FREQUENCY = 27000000;
static constexpr uint8_t UVC_ENTITY_INPUT_TERMINAL = 0x01;
static constexpr uint8_t UVC_ENTITY_OUTPUT_TERMINAL = 0x02;

#define TUD_VIDEO_CAPTURE_DESC_MJPEG_LEN \
  (TUD_VIDEO_DESC_IAD_LEN + TUD_VIDEO_DESC_STD_VC_LEN + (TUD_VIDEO_DESC_CS_VC_LEN + 1) + \
   TUD_VIDEO_DESC_CAMERA_TERM_LEN + TUD_VIDEO_DESC_OUTPUT_TERM_LEN + TUD_VIDEO_DESC_STD_VS_LEN + \
   (TUD_VIDEO_DESC_CS_VS_IN_LEN + 1) + TUD_VIDEO_DESC_CS_VS_FMT_MJPEG_LEN + \
   TUD_VIDEO_DESC_CS_VS_FRM_MJPEG_CONT_LEN + TUD_VIDEO_DESC_CS_VS_COLOR_MATCHING_LEN + \
   TUD_VIDEO_DESC_STD_VS_LEN + 7)

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_VIDEO_CAPTURE_DESC_MJPEG_LEN)

static uint8_t const desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0, 100),

    TUD_VIDEO_DESC_IAD(ITF_NUM_VIDEO_CONTROL, 2, STRID_UVC_CONTROL),
    TUD_VIDEO_DESC_STD_VC(ITF_NUM_VIDEO_CONTROL, 0, STRID_UVC_CONTROL),
    TUD_VIDEO_DESC_CS_VC(0x0150,
                         TUD_VIDEO_DESC_CAMERA_TERM_LEN + TUD_VIDEO_DESC_OUTPUT_TERM_LEN,
                         UVC_CLOCK_FREQUENCY,
                         ITF_NUM_VIDEO_STREAMING),
    TUD_VIDEO_DESC_CAMERA_TERM(UVC_ENTITY_INPUT_TERMINAL, 0, 0, 0, 0, 0, 0),
    TUD_VIDEO_DESC_OUTPUT_TERM(UVC_ENTITY_OUTPUT_TERMINAL, VIDEO_TT_STREAMING, 0,
                               UVC_ENTITY_INPUT_TERMINAL, 0),

    TUD_VIDEO_DESC_STD_VS(ITF_NUM_VIDEO_STREAMING, 0, 0, STRID_UVC_STREAMING),
    TUD_VIDEO_DESC_CS_VS_INPUT(1,
                               TUD_VIDEO_DESC_CS_VS_FMT_MJPEG_LEN +
                                   TUD_VIDEO_DESC_CS_VS_FRM_MJPEG_CONT_LEN +
                                   TUD_VIDEO_DESC_CS_VS_COLOR_MATCHING_LEN,
                               EPNUM_VIDEO_IN, 0, UVC_ENTITY_OUTPUT_TERMINAL, 0, 0, 0, 0),
    TUD_VIDEO_DESC_CS_VS_FMT_MJPEG(1, 1, 0, 1, 0, 0, 0, 0),
    TUD_VIDEO_DESC_CS_VS_FRM_MJPEG_CONT(1, 0, FRAME_WIDTH, FRAME_HEIGHT,
                                        FRAME_WIDTH * FRAME_HEIGHT * 8UL,
                                        FRAME_WIDTH * FRAME_HEIGHT * 16UL * FRAME_RATE,
                                        MAX_JPEG_FRAME_SIZE, FRAME_INTERVAL_100NS,
                                        FRAME_INTERVAL_100NS, FRAME_INTERVAL_100NS,
                                        FRAME_INTERVAL_100NS),
    TUD_VIDEO_DESC_CS_VS_COLOR_MATCHING(VIDEO_COLOR_PRIMARIES_BT709,
                                        VIDEO_COLOR_XFER_CH_BT709,
                                        VIDEO_COLOR_COEF_SMPTE170M),

    TUD_VIDEO_DESC_STD_VS(ITF_NUM_VIDEO_STREAMING, 1, 1, STRID_UVC_STREAMING),
    TUD_VIDEO_DESC_EP_ISO(EPNUM_VIDEO_IN, UVC_EP_SIZE, 1),
};

static tusb_desc_device_t const desc_device = {
    sizeof(tusb_desc_device_t),
    TUSB_DESC_DEVICE,
    0x0200,
    TUSB_CLASS_MISC,
    MISC_SUBCLASS_COMMON,
    MISC_PROTOCOL_IAD,
    CFG_TUD_ENDPOINT0_SIZE,
    0xCafe,
    0x4020,
    0x0100,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
    1,
};

extern "C" uint8_t const *tud_descriptor_device_cb(void) {
  return reinterpret_cast<uint8_t const *>(&desc_device);
}

extern "C" uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
  (void)index;
  return desc_configuration;
}

extern "C" uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void)langid;

  static uint16_t desc_str[32 + 1];
  static char const *const strings[] = {
      "\x09\x04",
      "Seeed Studio",
      "XIAO ESP32S3 Sense UVC",
      "0001",
      "UVC Control",
      "UVC Streaming",
  };

  size_t chr_count = 0;
  if (index == STRID_LANGID) {
    memcpy(&desc_str[1], strings[0], 2);
    chr_count = 1;
  } else {
    if (index >= (sizeof(strings) / sizeof(strings[0]))) {
      return nullptr;
    }

    const char *str = strings[index];
    chr_count = strlen(str);
    if (chr_count > 32) {
      chr_count = 32;
    }

    for (size_t i = 0; i < chr_count; ++i) {
      desc_str[1 + i] = str[i];
    }
  }

  desc_str[0] = static_cast<uint16_t>((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
  return desc_str;
}

extern "C" void tud_video_frame_xfer_complete_cb(uint_fast8_t ctl_idx, uint_fast8_t stm_idx) {
  (void)ctl_idx;
  (void)stm_idx;

  if (g_active_frame) {
    esp_camera_fb_return(g_active_frame);
    g_active_frame = nullptr;
  }
  g_usb_tx_busy = false;
}

extern "C" int tud_video_commit_cb(uint_fast8_t ctl_idx,
                                   uint_fast8_t stm_idx,
                                   video_probe_and_commit_control_t const *parameters) {
  (void)ctl_idx;
  (void)stm_idx;

  if (parameters && parameters->dwFrameInterval) {
    g_frame_interval_ms = parameters->dwFrameInterval / 10000UL;
  }
  return VIDEO_ERROR_NONE;
}

static void sendCameraFrameIfNeeded() {
  if (!tud_mounted() || !tud_video_n_streaming(0, 0)) {
    if (g_active_frame && !g_usb_tx_busy) {
      esp_camera_fb_return(g_active_frame);
      g_active_frame = nullptr;
    }
    return;
  }

  if (g_usb_tx_busy || g_active_frame) {
    return;
  }

  const uint32_t now = millis();
  if ((now - g_last_frame_ms) < g_frame_interval_ms) {
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    delay(5);
    return;
  }

  if (fb->format != PIXFORMAT_JPEG || fb->len == 0 || fb->len > MAX_JPEG_FRAME_SIZE) {
    esp_camera_fb_return(fb);
    return;
  }

  g_active_frame = fb;
  g_usb_tx_busy = tud_video_n_frame_xfer(0, 0, fb->buf, fb->len);
  if (!g_usb_tx_busy) {
    esp_camera_fb_return(g_active_frame);
    g_active_frame = nullptr;
    return;
  }

  g_last_frame_ms = now;
}

void setup() {
  log_i("Starting XIAO ESP32S3 Sense UVC camera");

  if (!initCamera()) {
    log_e("Camera initialization failed");
    return;
  }

  USB.VID(0xCafe);
  USB.PID(0x4020);
  USB.usbClass(TUSB_CLASS_MISC);
  USB.usbSubClass(MISC_SUBCLASS_COMMON);
  USB.usbProtocol(MISC_PROTOCOL_IAD);
  USB.manufacturerName("Seeed Studio");
  USB.productName("XIAO ESP32S3 Sense UVC");
  USB.serialNumber("0001");
  USB.begin();
}

void loop() {
  sendCameraFrameIfNeeded();
  delay(1);
}
