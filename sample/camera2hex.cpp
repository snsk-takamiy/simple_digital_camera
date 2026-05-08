//使用するライブラリを読み込みます。
#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"
#include <SPI.h>

// XIAO ESP32S3 Sense のカメラ用ピン設定です。
// カメラは基板上の専用コネクタにつながっているため、ここは基本的に変更しません。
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

// カメラを使える状態に初期化する関数です。
// 成功したら true、失敗したら false を返します。
static bool initCamera() {
  camera_config_t config = {};

  // カメラのクロックとデータ線を、XIAO ESP32S3 Sense のピン番号に割り当てます。
  config.ledc_channel = LEDC_CHANNEL_0; // カメラのクロック信号を生成するための LEDC チャンネルです。LEDC は ESP32 のハードウェアタイマーで、カメラに安定したクロックを供給するために使います。
  config.ledc_timer = LEDC_TIMER_0; // カメラのクロック信号を生成するための LEDC タイマーです。LEDC タイマーは、指定した周波数でクロック信号を生成するために使います。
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
  config.pin_pwdn = -1; // 電源制御ピンは使わないため、-1 を指定します。
  config.pin_reset = -1; // リセットピンは使わないため、-1 を指定します。

  // カメラへ与えるクロックです。20MHz は OV2640 でよく使われる設定です。
  config.xclk_freq_hz = 20000000;

  // LCD と同じ 240x240 ピクセルで取得します。
  // RGB565 は 1ピクセルを 16bit で表す形式で、LCD にそのまま送りやすい形式。
  // RGB565 とは、赤が 5bit、緑が 6bit、青が 5bit の合計 16bit で色を表すフォーマット。
  config.frame_size = FRAMESIZE_240X240;
  config.pixel_format = PIXFORMAT_RGB565;

  // 常に最新フレームを取得する設定です。
  // 古いフレームが溜まりにくくなり、リアルタイム表示に向いています。
  config.grab_mode = CAMERA_GRAB_LATEST;

  // フレームバッファは PSRAM に置きます。
  // PSRAM が使える場合は 2枚分確保して、表示中にも次の撮影ができるようにします。PSRAM がない場合はフレームバッファを 1枚だけ確保します。
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.fb_count = psramFound() ? 2 : 1;

  // RGB565 では JPEG 圧縮を使わないため、この値はあまり関係ない。
  config.jpeg_quality = 12;

  // 設定内容でカメラを初期化します。
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    // 念のため、初期化後にも解像度と色形式を再設定します。
    sensor->set_framesize(sensor, FRAMESIZE_240X240);
    sensor->set_pixformat(sensor, PIXFORMAT_RGB565);

    // カメラの取り付け向きに合わせて上下・左右を補正します。
    // 左右が反転して見える場合は set_hmirror の 0/1 を変更します。
    // 上下が反転して見える場合は set_vflip の 0/1 を変更します。
    sensor->set_vflip(sensor, 1);
    sensor->set_hmirror(sensor, 0);
  }

  return true;
}

// JPEG のバイト列を 16進数のテキストとしてシリアルへ出力します。
// 例: FF D8 FF E0 ...
static void printJpegHex(const uint8_t *jpegBuffer, size_t jpegLength) {
  for (size_t i = 0; i < jpegLength; i++) {
    Serial.printf("%02X", jpegBuffer[i]);

    if (i + 1 < jpegLength) {
      Serial.print(' ');
    }

    // 長すぎる 1 行を避けるため、32 バイトごとに改行します。
    if (i % 32 == 31) {
      Serial.println();
    }
  }

  Serial.println();
}

void setup() {
  // PC のシリアルモニタにログを出すための初期化です。
  Serial.begin(115200);
  delay(1000);
  // カメラの初期化に失敗した場合は、シリアルモニタにエラーを表示します。
  if (!initCamera()) {
    Serial.println("Camera initialization failed");
  }

  delay(100);
  // カメラから 1フレーム分の画像を取得します。
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    delay(100);
    return;
  }

  // 取得した RGB565 フレームを JPEG データへ変換します。
  uint8_t *jpegBuffer = nullptr;
  size_t jpegLength = 0;
  bool converted = frame2jpg(fb, 80, &jpegBuffer, &jpegLength);

  if (!converted || jpegBuffer == nullptr || jpegLength == 0) {
    Serial.println("JPEG conversion failed");
    esp_camera_fb_return(fb);
    return;
  }

  // 変換した JPEG データを、16進数テキストとしてシリアルへ出力します。hex をバイナリへ変換すれば見れる！
  printJpegHex(jpegBuffer, jpegLength);

  // frame2jpg() が確保した JPEG 用メモリを解放します。
  free(jpegBuffer);

  // カメラのフレームバッファを返却します。
  esp_camera_fb_return(fb);
}

void loop() {
  
}
