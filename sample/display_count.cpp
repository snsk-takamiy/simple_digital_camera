//使用するライブラリを読み込みます。
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GC9A01A.h>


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

//カウンター
int counter = 0;

void setup() {
  // PC のシリアルモニタにログを出すための初期化です。
  Serial.begin(115200);
  delay(1000);
  Serial.println("XIAO ESP32S3 Sense + GC9A01 LCD");

  // LCD のバックライトを点灯します。
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  // LCD 用の SPI とディスプレイを初期化します。
  lcdSpi.begin(LCD_SCLK, -1, LCD_MOSI, LCD_CS);
  display.begin(LCD_SPI_FREQ);

  // 表示の向きを設定します。0, 1, 2, 3 の値で回転方向を変更できます。
  display.setRotation(0);
  display.fillScreen(GC9A01A_BLACK);

  // テキストの色とサイズを設定します。
  display.setTextColor(GC9A01A_WHITE); // テキストの色を白に設定
  display.setTextSize(2); // テキストサイズを2倍に設定

}

void loop() {
  //ループの度に黒く塗りつぶして、テキストを再表示します。
  display.fillScreen(GC9A01A_BLACK);
  //ハロワのテキストを表示します。
  display.setCursor(40, 100);
  display.println("Hello, World!");

  //カウンターを表示します。
  display.setCursor(40, 120);
  display.println("Counter: " + String(counter));
  
  //カウンターに1を足します。
  counter++;
  delay(1000); //1秒何もしない。
  //カウンターが10を超えたらリセットします。
  if (counter > 10) {
    counter = 0; //カウンターを0にリセットします。
  }
}