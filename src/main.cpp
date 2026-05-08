//使用するライブラリを読み込みます。
#include <Arduino.h>

//setup
void setup() {
  //シリアル通信を開始します。
  Serial.begin(115200);
}

void loop() {
  //シリアルモニタに"Hello, World!"と表示します。
  Serial.println("Hello, World!");
  //1秒待ちます。
  delay(1000);
}