/*
  超音波桌球（發球機挑戰）— AMB82-MINI 感測端
  ------------------------------------------------
  功能：每 30 ms 用 HC-SR04 量一次距離，經中位數濾波後
        透過 USB 序列埠 (115200) 傳給電腦上的網頁遊戲。

  輸出格式（一行一筆）：
    D,<距離 cm，小數一位>     例：D,47.3
    D,-1                      量不到（太近 / 太遠 / 沒有回波）
  開機時會先送出一行以 # 開頭的說明文字，網頁會忽略它。

  接線（HC-SR04 → AMB82-MINI）：
    VCC  → 5V
    GND  → GND
    Trig → TRIG_PIN（3.3V 輸出即可觸發）
    Echo → 1kΩ → ECHO_PIN，且 ECHO_PIN → 2kΩ → GND   （分壓：5V → 約 3.3V）
    ※ 若使用 3.3V 版本模組（HC-SR04P / RCWL-9610），VCC 接 3V3，可不用分壓。

  腳位：Trig 接 GPIO 2、Echo 接 GPIO 1（板子上標示的 Arduino 腳位編號）。
        之後若要改接其他腳位，只要改下面兩行。
*/

#define TRIG_PIN 2
#define ECHO_PIN 1

// 取樣間隔：HC-SR04 兩次量測間至少要隔約 25 ms，否則會收到上一次的回波
const unsigned long SAMPLE_MS = 30;
// pulseIn 逾時：25 ms 約等於 4.3 m，超過就當作量不到，避免卡住
const unsigned long ECHO_TIMEOUT_US = 25000;
const float MIN_CM = 2.0;
const float MAX_CM = 400.0;

// 1 = 使用三點中位數濾波（去除偶發亂跳，約多 1 個取樣的延遲）
// 0 = 直接輸出原始值（延遲最低，但比較會跳）
#define USE_MEDIAN 1

float hist[3] = {-1, -1, -1};
uint8_t hidx = 0;
unsigned long lastSample = 0;

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;            // 逾時：沒有回波

  float cm = us / 58.0f;             // 聲速約 343 m/s，來回距離 → 每公分約 58 µs
  if (cm < MIN_CM || cm > MAX_CM) return -1;
  return cm;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  delay(200);
  Serial.println("# USPONG READY  format: D,<cm>");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;

  float cm = readDistanceCm();
  float out = cm;

#if USE_MEDIAN
  if (cm > 0) {
    hist[hidx] = cm;
    hidx = (hidx + 1) % 3;
    if (hist[0] > 0 && hist[1] > 0 && hist[2] > 0) {
      out = median3(hist[0], hist[1], hist[2]);
    }
  }
#endif

  Serial.print("D,");
  Serial.println(out, 1);
}
