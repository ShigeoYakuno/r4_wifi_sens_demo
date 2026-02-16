/**
 * MAX31865 RTDセンサ SPI通信デモ
 * Arduino UNO R4 WiFi
 *
 * SPI ピンアサイン:
 *   SCK  : D13 (ハードウェアSPI)
 *   MOSI : D11 (ハードウェアSPI)
 *   MISO : D12 (ハードウェアSPI)
 *   CS   : D10
 *
 * MAX31865 接続 (Adafruitブレークアウト等):
 *   VIN -> 5V, GND -> GND
 *   SDI -> MOSI(D11), SDO -> MISO(D12), SCK -> D13, CS -> D10
 */

#include <Arduino.h>
#include <SPI.h>
#include <WiFiS3.h>
#include <WiFiUdp.h>
#include "ArduinoGraphics.h"
#include "Arduino_LED_Matrix.h"

ArduinoLEDMatrix matrix;

// ============ WiFi / UDP 設定 ============
const char WIFI_SSID[] = "PE_IOT_GATEWAY_1";
const char WIFI_PASS[] = "12345678";

const uint8_t CHILD_NO = 2;          // このArduinoの子機番号
const uint16_t PARENT_PORT = 50000;  // 親機UDP受信ポート

IPAddress localIp(192, 168, 4, 12);  // このArduinoの固定IP
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(192, 168, 4, 1);

WiFiUDP udp;
unsigned long g_seq = 0;  // 送信シーケンス番号

// WiFi接続ヘルパ
void setupWifi() {
  Serial.println(F("[WiFi] Connecting..."));

  WiFi.disconnect();
  WiFi.config(localIp, dns, gateway, subnet);  // 静的IP設定
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long start = millis();
  const unsigned long timeout = 15000;
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeout) {
    delay(500);
    Serial.print(F("."));
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("[WiFi] Connected, IP: "));
    Serial.println(WiFi.localIP());
    udp.begin(PARENT_PORT);  // 任意ローカルポート（ここでは親機ポートと同じに）
  } else {
    Serial.println(F("[WiFi] Connection failed"));
  }
}

// 温度を親機にUDP送信（0.1℃単位）
// 仕様準拠JSON:
// {"child_no":1,"aht_t01":253,"aht_rh01":482,"bmp_t01":251,"bmp_p01":100845,"aht_ok":true,"bmp_ok":true,"seq":123,"rssi":-65}\n
// sensorOk: true=正常取得, false=センサ異常
void sendTempToGateway(float tempC, bool sensorOk) {
  if (WiFi.status() != WL_CONNECTED) {
    // 簡易再接続
    setupWifi();
    if (WiFi.status() != WL_CONNECTED) {
      return;  // まだ未接続なら送信しない
    }
  }

  int temp_x10 = (int)roundf(tempC * 10.0f);  // 0.1℃単位整数

  char buf[180];
  int len = snprintf(
      buf, sizeof(buf),
      "{\"child_no\":%u,\"aht_t01\":%d,\"aht_rh01\":%u,"
      "\"bmp_t01\":%d,\"bmp_p01\":%lu,"
      "\"aht_ok\":%s,\"bmp_ok\":%s,"
      "\"seq\":%lu,\"rssi\":%d}\n",
      (unsigned int)CHILD_NO,
      temp_x10,               // 温度（0.1℃単位）
      (unsigned int)0,        // 湿度はダミー0
      (int)0,                 // BMP温度はダミー0
      (unsigned long)0,       // 気圧はダミー0
      sensorOk ? "true" : "false",
      "false",                // BMPセンサは未搭載とみなしfalse
      (unsigned long)g_seq++, // シーケンス番号
      0                       // RSSIはダミー0
  );

  udp.beginPacket(IPAddress(192, 168, 4, 1), PARENT_PORT);
  udp.write((const uint8_t *)buf, len);
  udp.endPacket();
}

// ============ MAX31865 ピン設定 ============
const uint8_t MAX31865_CS = 10;

// ============ MAX31865 レジスタ定義 ============
#define MAX31865_CONFIG_REG   0x00
#define MAX31865_RTDMSB_REG   0x01
#define MAX31865_RTDLSB_REG   0x02
#define MAX31865_FAULTSTAT_REG 0x07

#define MAX31865_CONFIG_BIAS    0x80
#define MAX31865_CONFIG_1SHOT   0x20
#define MAX31865_CONFIG_3WIRE   0x10
#define MAX31865_CONFIG_FAULTSTAT 0x02

// PT100パラメータ (AdafruitブレークアウトはRref=430Ω)
#define RTD_NOMINAL  100.0f   // PT100: 100Ω @ 0°C
#define RREF         430.0f   // 参照抵抗 (Adafruit標準)
#define RTD_A        3.9083e-3
#define RTD_B        (-5.775e-7)

// ============ SPI ヘルパー関数 ============

/** 8ビットレジスタ読み取り (読み取り時はアドレスに0x80を付けない) */
uint8_t max31865_read8(uint8_t addr) {
  uint8_t buf[2];
  addr &= 0x7F;  // 読み取り: 上位ビット0

  digitalWrite(MAX31865_CS, LOW);
  SPI.transfer(addr);
  buf[0] = SPI.transfer(0xFF);
  digitalWrite(MAX31865_CS, HIGH);

  return buf[0];
}

/** 16ビットレジスタ読み取り (MSB first) */
uint16_t max31865_read16(uint8_t addr) {
  uint8_t msb, lsb;
  addr &= 0x7F;

  digitalWrite(MAX31865_CS, LOW);
  SPI.transfer(addr);
  msb = SPI.transfer(0xFF);
  lsb = SPI.transfer(0xFF);
  digitalWrite(MAX31865_CS, HIGH);

  return ((uint16_t)msb << 8) | lsb;
}

/** 8ビットレジスタ書き込み */
void max31865_write8(uint8_t addr, uint8_t data) {
  addr |= 0x80;  // 書き込み: 上位ビット1

  digitalWrite(MAX31865_CS, LOW);
  SPI.transfer(addr);
  SPI.transfer(data);
  digitalWrite(MAX31865_CS, HIGH);
}

// ============ MAX31865 制御 ============

/** フォルトクリア */
void max31865_clearFault(void) {
  uint8_t cfg = max31865_read8(MAX31865_CONFIG_REG);
  cfg &= ~0x2C;
  cfg |= MAX31865_CONFIG_FAULTSTAT;
  max31865_write8(MAX31865_CONFIG_REG, cfg);
}

/** RTD生値の読み取り (ワンショット変換) */
uint16_t max31865_readRTD(void) {
  max31865_clearFault();

  // バイアスON
  uint8_t cfg = max31865_read8(MAX31865_CONFIG_REG);
  max31865_write8(MAX31865_CONFIG_REG, cfg | MAX31865_CONFIG_BIAS);
  delay(10);

  // ワンショット変換開始
  cfg = max31865_read8(MAX31865_CONFIG_REG);
  max31865_write8(MAX31865_CONFIG_REG, cfg | MAX31865_CONFIG_1SHOT);
  delay(65);  // 変換完了待ち (最大21ms×3程度の余裕)

  uint16_t rtd = max31865_read16(MAX31865_RTDMSB_REG);

  // バイアスOFF (自己発熱低減)
  cfg = max31865_read8(MAX31865_CONFIG_REG);
  max31865_write8(MAX31865_CONFIG_REG, cfg & ~MAX31865_CONFIG_BIAS);

  rtd >>= 1;  // 15bit有効
  return rtd;
}

/** RTD抵抗値[Ω]を温度[°C]に変換 (PT100 Callendar-Van Dusen) */
float rtdToTemperature(uint16_t rtdRaw, float rtdNominal, float rref) {
  float rt = (float)rtdRaw / 32768.0f * rref;
  float z1, z2, z3, z4, temp;

  z1 = -RTD_A;
  z2 = RTD_A * RTD_A - (4.0f * RTD_B);
  z3 = (4.0f * RTD_B) / rtdNominal;
  z4 = 2.0f * RTD_B;

  temp = z2 + (z3 * rt);
  temp = (sqrt(temp) + z1) / z4;

  if (temp >= 0.0f) return temp;

  // 負温度用の多項式近似
  float rpoly = rt / rtdNominal * 100.0f;
  temp = -242.02f + 2.2228f * rpoly;
  temp += 2.5859e-3f * rpoly * rpoly;
  temp -= 4.8260e-6f * rpoly * rpoly * rpoly;
  temp -= 2.8183e-8f * rpoly * rpoly * rpoly * rpoly;
  temp += 1.5243e-10f * rpoly * rpoly * rpoly * rpoly * rpoly;
  return temp;
}

// ============ setup / loop ============

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ;  // R4 WiFiはUSB CDC、接続待ち
  }
  delay(500);
  Serial.println(F("MAX31865 SPI Demo - Arduino R4 WiFi"));
  Serial.println(F("================================="));

  // WiFi初期化・接続
  setupWifi();

  // CSピン
  pinMode(MAX31865_CS, OUTPUT);
  digitalWrite(MAX31865_CS, HIGH);

  // SPI初期化 (MAX31865: Mode1, MSB first, 1MHz推奨)
  SPI.begin();
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));

  // 初期読み取りで通信確認
  uint8_t config = max31865_read8(MAX31865_CONFIG_REG);
  uint8_t fault = max31865_read8(MAX31865_FAULTSTAT_REG);

  Serial.print(F("Config Reg (0x00): 0x"));
  Serial.println(config, HEX);
  Serial.print(F("Fault Reg (0x07): 0x"));
  Serial.println(fault, HEX);

  if (config == 0xFF && fault == 0xFF) {
    Serial.println(F("\n[WARN] 0xFFのみ返却 - 接続/配線を確認してください"));
  } else {
    Serial.println(F("\nSPI通信OK"));
  }
  Serial.println();

  // LEDマトリクス初期化
  matrix.begin();
}

// ループを止めないための非ブロッキング用
static float displayTemp = 0.0f;  // LEDに表示中の温度
static unsigned long lastSensorRead = 0;  // 0 = 初回即読み取り
static const unsigned long SENSOR_INTERVAL_MS = 2000;
static const unsigned long SPLASH_DURATION_MS = 1500;  // 電源ON時 "SCREEN" 表示時間

/** LEDマトリクスにテキストを表示 (スクロール)
 *  注意: loopが止まると消灯するため、delay()を使わず呼び出し続けること */
void displayTextOnMatrix(const char* text) {
  matrix.beginDraw();
  matrix.stroke(0xFFFFFFFF);
  matrix.textScrollSpeed(80);
  matrix.textFont(Font_4x6);
  matrix.beginText(0, 1, 0xFF, 0xFF, 0xFF);
  matrix.print(text);
  matrix.endText(SCROLL_LEFT);
  matrix.endDraw();
}

/** LEDマトリクスに温度を表示 (小数点第1位、スクロール) */
void displayTempOnMatrix(float tempC) {
  char buf[20];
  float rounded = roundf(tempC * 10) / 10;
  snprintf(buf, sizeof(buf), "  %.1f  ", rounded);  // 前後にスペース（ライブラリ安定性）
  displayTextOnMatrix(buf);
}

void loop() {
  unsigned long now = millis();

  if (now < SPLASH_DURATION_MS) {
    displayTextOnMatrix("SYS START");
    return;
  }

  // 2秒ごとにセンサ読み取り（delayを使わず、ループは常に回し続ける）
  if (lastSensorRead == 0 || (now - lastSensorRead >= SENSOR_INTERVAL_MS)) {
    lastSensorRead = now;

    uint8_t fault = max31865_read8(MAX31865_FAULTSTAT_REG);
    if (fault != 0) {
      Serial.print(F("Fault: 0x"));
      Serial.print(fault, HEX);
      if (fault & 0x80) Serial.print(F(" [HIGHTHRESH]"));
      if (fault & 0x40) Serial.print(F(" [LOWTHRESH]"));
      if (fault & 0x20) Serial.print(F(" [REFINLOW]"));
      if (fault & 0x10) Serial.print(F(" [REFINHIGH]"));
      if (fault & 0x08) Serial.print(F(" [RTDINLOW]"));
      if (fault & 0x04) Serial.print(F(" [OVUV]"));
      Serial.println();
    }

    uint16_t rtdRaw = max31865_readRTD();
    float rtOhm = (float)rtdRaw / 32768.0f * RREF;
    displayTemp = rtdToTemperature(rtdRaw, RTD_NOMINAL, RREF);

    Serial.print(F("RTD Raw: "));
    Serial.print(rtdRaw);
    Serial.print(F("  |  Resistance: "));
    Serial.print(rtOhm, 3);
    Serial.print(F(" ohm  |  Temp: "));
    Serial.print(displayTemp, 2);
    Serial.println(F(" C"));

    // 温度データを親機へUDP送信（湿度・気圧・RSSIはダミー0）
    sendTempToGateway(displayTemp, fault == 0);
  }

  // 毎ループ描画（重要: delay禁止。マルチプレックス更新のためループを止めない）
  displayTempOnMatrix(displayTemp);
}
