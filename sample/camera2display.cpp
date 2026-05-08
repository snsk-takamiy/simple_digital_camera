//使用するライブラリを読み込みます。
#include <Arduino.h>
#include "esp_camera.h"
#include <SPI.h>
#include <Adafruit_GC9A01A.h>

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

// Waveshare 1.28inch LCD Module のピン設定です。
// この LCD は GC9A01 というコントローラを使う 240x240 ピクセルの SPI 液晶です。
// 配線の想定:
// LCD VCC -> 3V3, GND -> GND, DIN -> D10/GPIO9, CLK -> D8/GPIO7,
// CS -> D1/GPIO2, DC -> D2/GPIO3, RST -> D3/GPIO4, BL -> D4/GPIO5.
static constexpr int LCD_MOSI = 9; //マスターアウト・スレーブイン (MOSI) ピン
static constexpr int LCD_SCLK = 7; //シリアルクロック (SCLK) ピン
static constexpr int LCD_CS = 2; //チップセレクト (CS) ピン
static constexpr int LCD_DC = 3; //データ/コマンド (DC) ピン
static constexpr int LCD_RST = 4; //リセット (RST) ピン
static constexpr int LCD_BL = 5; //バックライト (BL) ピン
static constexpr uint32_t LCD_SPI_FREQ = 40000000; // LCD と通信する SPI の周波数 (40MHz)

// LCD との通信に使うSPIバス(VSPIかHSPI選べる)と、GC9A01 用の表示オブジェクトを作ります。
SPIClass lcdSpi(HSPI);
Adafruit_GC9A01A display(&lcdSpi, LCD_DC, LCD_CS, LCD_RST); 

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

// エラーが起きたとき、LCD に赤い文字でメッセージを表示します。
static void showError(const char *message) {
  display.fillScreen(GC9A01A_BLACK);
  display.setTextColor(GC9A01A_RED);
  display.setTextSize(2);
  display.setCursor(18, 104);
  display.println(message);
}

// カメラから受け取った 1フレーム分の画像を LCD に描画します。
static void drawCameraFrame(camera_fb_t *fb) {
  // 複数の描画命令をまとめて送るため、SPI 通信を開始します。
  display.startWrite();

  // LCD のどの範囲に描くかを指定します。
  // ここでは左上 (0, 0) から、フレーム全体を描きます。
  display.setAddrWindow(0, 0, fb->width, fb->height);

  // カメラの RGB565 データを LCD に送ります。
  // 最後の true は、カメラ側のバイト順を崩さず送るための指定です。
  display.writePixels(reinterpret_cast<uint16_t *>(fb->buf), fb->width * fb->height, true, true);

  // SPI 通信を終了します。
  display.endWrite();
}

void setup() {
  // PC のシリアルモニタにログを出すための初期化です。
  Serial.begin(115200);
  delay(1000);
  Serial.println("XIAO ESP32S3 Sense camera to GC9A01 LCD");

  // LCD のバックライトを点灯します。
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  // LCD 用の SPI とディスプレイを初期化します。
  lcdSpi.begin(LCD_SCLK, -1, LCD_MOSI, LCD_CS);
  display.begin(LCD_SPI_FREQ);

  // 表示の向きを設定します。0, 1, 2, 3 の値で回転方向を変更できます。
  display.setRotation(0);
  display.fillScreen(GC9A01A_BLACK);

  // カメラの初期化に失敗した場合は、LCD にエラーを表示します。
  if (!initCamera()) {
    showError("CAM ERROR");
  }
}

void loop() {
  // カメラから 1フレーム分の画像を取得します。
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    delay(100);
    return;
  }

  // 期待した形式とサイズのフレームだけを LCD に描画します。
  if (fb->format == PIXFORMAT_RGB565 && fb->width == 240 && fb->height == 240) {
    drawCameraFrame(fb);
  }

  // 取得したフレームバッファを返却します。
  // これを忘れると、次のフレームを取得できなくなることがあります。
  esp_camera_fb_return(fb);
}
