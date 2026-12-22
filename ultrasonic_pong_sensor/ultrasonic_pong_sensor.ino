/*
  超音波桌球（發球機挑戰）— AMB82-MINI 感測端  v2
  ------------------------------------------------
  功能：
    1. 每 30 ms 用 HC-SR04 量一次距離，經三點中位數濾波後由 USB 序列埠 (115200) 輸出。
    2. 板上即時揮拍偵測（距離在短時間內快速縮短），偵測到時綠燈閃一下。
    3. 兩種輸出模式：
         遊戲模式（預設）：機器格式，給網頁遊戲 / Dashboard 讀
         文字模式：Serial Monitor 直接看得懂的距離與狀態
    4. 內建量測測試：連續取 100 筆，輸出有效率、平均、標準差、最小、最大值（測試報告用）。
    5. （選用）Wi-Fi + MQTT：把距離資料與揮拍事件送到 MQTT Broker，給 Web Dashboard 即時顯示。

  ── 序列埠輸出格式（一行一筆）──────────────────────────
    D,<cm>          距離（小數一位），-1 代表量不到          例：D,47.3
    S,<cm/s>        板上偵測到揮拍，後面是推進速度            例：S,235
    # ...           說明 / 測試結果，網頁會忽略               例：# TEST n=100 ...

  ── 序列埠指令（在 Serial Monitor 輸入一個字母後送出）─────
    v  文字模式（Serial Monitor 用）     g  遊戲模式（網頁用，預設）
    t  量測測試 100 筆                   ?  顯示說明
    h  綠燈長亮 0.3 秒（遊戲：回擊成功）  m  藍燈長亮 0.3 秒（遊戲：漏接）

  ── LED（板載，不用另外接線）─────────────────────────────
    綠燈 LED_G (PE6)：偵測到揮拍閃 0.1 秒；收到 h 亮 0.3 秒
    藍燈 LED_B (PF9)：超過 0.5 秒量不到距離就恆亮（提醒拍子沒對準）；收到 m 亮 0.3 秒

  ── 接線（HC-SR04 → AMB82-MINI）─────────────────────────
    VCC  → V_USB（板上絲印，USB 的 5V；不要接 VDD33）
    GND  → GND（一定要共地）
    Trig → pin 2 (PF7)   3.3V 輸出即可觸發 HC-SR04
    Echo → 1kΩ → pin 1 (PF6)，且 pin 1 → 2kΩ → GND
           分壓：5V × 2k / (1k + 2k) ≈ 3.33V，避免 5V 打進 3.3V GPIO
    ※ 若使用 3.3V 版本模組（HC-SR04P / RCWL-9610），VCC 接 3V3，可不用分壓。
    ※ pin 1/2 只有 PWM / SPI1 功能，不會佔用 UART、I²C、LOG 或攝影機相關腳位。
*/

#define TRIG_PIN 2   // PF7
#define ECHO_PIN 1   // PF6

// 1 = 使用三點中位數濾波（去除偶發亂跳，約多 1 個取樣的延遲）
// 0 = 直接輸出原始值（延遲最低，但比較會跳）
#define USE_MEDIAN 1

// 1 = 開啟 Wi-Fi + MQTT（記得改下面的 SSID / 密碼 / DEVICE_ID）
// 0 = 只用 USB 序列埠（玩遊戲時建議 0，延遲最穩定）
#define USE_MQTT 0

// ───────── 量測參數 ─────────
// 取樣間隔：HC-SR04 兩次量測間至少要隔約 25 ms，否則會收到上一次的回波
//（Datasheet 建議 60 ms，為了遊戲反應速度取 30 ms，取捨分析見報告）
const unsigned long SAMPLE_MS = 30;
// pulseIn 逾時：25 ms 約等於 4.3 m，超過就當作量不到，避免卡住
const unsigned long ECHO_TIMEOUT_US = 25000;
const float MIN_CM = 2.0;
const float MAX_CM = 400.0;

// ───────── 板上揮拍偵測參數（Dashboard 用；遊戲網頁有自己的參數）─────────
const float SWING_DROP_CM = 15.0;          // 時間窗內距離縮短超過這個值就算揮拍
// 300 ms：實測輕推（45→25 cm）約 50–80 cm/s，160 ms 內只縮短 11–14 cm 會漏抓；
// 300 ms 內縮短 15 cm ⇒ 約 50 cm/s 以上才算，「慢慢靠近」(約 12 cm/s) 仍不會觸發
const unsigned long SWING_LOOKBACK_MS = 300;
const unsigned long SWING_COOLDOWN_MS = 350;   // 要比 LOOKBACK 長，否則同一次推拍會被算兩次
const float SWING_START_MAX_CM = 120.0;    // 起點太遠（牆壁）不算
// 防誤判（實測：手推 100–470 cm/s；誤判多為 1100–2100 cm/s，發生在距離單筆跳變時）
const float SWING_MAX_SPEED = 800.0;       // 超過這個速度不是手推，是回波跳到別的物體
const float SWING_MAX_STEP_CM = 20.0;      // 相鄰兩筆最多縮短 20 cm（約 670 cm/s），超過視為跳變
const float SWING_BACK_TOL_CM = 3.0;       // 推進過程中允許的反向抖動
const int   SWING_MIN_STEPS = 2;           // 至少連續 2 段都在縮短，單筆跳變不算

// ───────── 文字模式的狀態分區 ─────────
const float ZONE_TOO_NEAR = 5.0;
const float ZONE_HIT = 30.0;
const float ZONE_READY = 70.0;

#if USE_MQTT
#include <WiFi.h>
#include <PubSubClient.h>
char ssid[] = "你的 Wi-Fi 名稱";
char pass[] = "你的 Wi-Fi 密碼";
const char* MQTT_HOST = "broker.emqx.io";   // 公共測試 Broker，Dashboard 預設也連這台
const uint16_t MQTT_PORT = 1883;
#define DEVICE_ID "uspong_7f3k"                  // 改成你們的組別代號，避免和別組的 topic 撞在一起
const char* T_DIST   = "uspong/" DEVICE_ID "/dist";    // {"t":毫秒,"d":[cm,cm,...]}
const char* T_EVENT  = "uspong/" DEVICE_ID "/event";   // {"t":毫秒,"swing":速度}
const char* T_STATUS = "uspong/" DEVICE_ID "/status";  // online / offline（retained）
const char* T_CMD    = "uspong/" DEVICE_ID "/cmd";     // 送一個字母，同序列埠指令
const unsigned long MQTT_PUB_MS = 100;                  // 至少間隔 100 ms 打包一次；量測每 30 ms 一筆，實測約每 120 ms 一包（4 筆）
const unsigned long MQTT_RETRY_MS = 10000;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
bool wifiOk = false;
unsigned long lastMqttTry = 0, lastMqttPub = 0;
char distBuf[96];
int distLen = 0;
#endif

// ───────── 狀態 ─────────
enum Mode { MODE_GAME, MODE_TEXT };
Mode mode = MODE_GAME;

float hist[3] = {-1, -1, -1};
uint8_t hidx = 0;
unsigned long lastSample = 0;
unsigned long lastValidMs = 0;
unsigned long lastTextMs = 0;
float lastRaw = -1;

// 揮拍偵測用的環形緩衝區（最近 16 筆，約 480 ms）
const int RING = 16;
float ringD[RING];
unsigned long ringT[RING];
int ringHead = 0, ringCount = 0;
unsigned long lastSwingMs = 0;
float lastSwingSpeed = 0;
unsigned long lastInvalidMs = 0;        // 最近一次量不到的時間（量不到前後的資料不可信）
const char* swingRejectReason = 0;      // 文字模式顯示被過濾的疑似誤判
float swingRejectSpeed = 0;

// 量測測試（Welford 演算法算平均與標準差）
int testLeft = 0, testN = 0, testValid = 0;
double testMean = 0, testM2 = 0;
float testMin = 0, testMax = 0;

// LED 定時關閉
unsigned long greenOffAt = 0, blueFlashOffAt = 0;

// ───────── 工具函式 ─────────
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);             // Datasheet：Trig 需 ≥10 µs 高電位
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;            // 逾時：沒有回波

  float cm = us / 58.0f;             // Datasheet：距離(cm) = 高電位時間(µs) / 58
  if (cm < MIN_CM || cm > MAX_CM) return -1;
  return cm;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

// 把距離轉成小數一位字串（不依賴 printf 的浮點支援）
void fmt1(char* buf, size_t n, float v) {
  if (v < 0) { snprintf(buf, n, "-1"); return; }
  long t = (long)(v * 10 + 0.5f);
  snprintf(buf, n, "%ld.%ld", t / 10, t % 10);
}

const char* zoneName(float cm) {
  if (cm < 0) return "量不到（太遠 / 角度偏 / 沒有東西）";
  if (cm < ZONE_TOO_NEAR) return "太近（< 5 cm，可能不準）";
  if (cm < ZONE_HIT) return "擊球區";
  if (cm < ZONE_READY) return "待機區（拍子準備位置）";
  return "遠方 / 背景";
}

void printHelp() {
  Serial.println("# USPONG v2  format: D,<cm> | S,<cm/s> | # comment");
  Serial.println("# 指令: v=文字模式  g=遊戲模式  t=量測測試100筆  h/m=LED回饋  ?=說明");
}

void startTest() {
  testLeft = 100; testN = 0; testValid = 0;
  testMean = 0; testM2 = 0; testMin = 1e9; testMax = -1e9;
  Serial.println("# TEST 開始：連續量測 100 筆（約 3 秒），請保持目標不動…");
}

void finishTest() {
  double sd = testValid > 1 ? sqrt(testM2 / (testValid - 1)) : 0;
  Serial.print("# TEST n="); Serial.print(testN);
  Serial.print(" valid="); Serial.print(testValid);
  Serial.print(" ("); Serial.print(testN ? 100.0 * testValid / testN : 0, 1); Serial.print("%)");
  if (testValid > 0) {
    Serial.print(" mean="); Serial.print(testMean, 2);
    Serial.print(" sd="); Serial.print(sd, 2);
    Serial.print(" min="); Serial.print(testMin, 1);
    Serial.print(" max="); Serial.print(testMax, 1);
  }
  Serial.println(" cm");
}

void handleCommand(char c) {
  switch (c) {
    case 'v': mode = MODE_TEXT; Serial.println("# 切換到文字模式（輸入 g 回到遊戲模式）"); break;
    case 'g': mode = MODE_GAME; Serial.println("# 切換到遊戲模式"); break;
    case 't': startTest(); break;
    case 'h': digitalWrite(LED_G, HIGH); greenOffAt = millis() + 300; break;
    case 'm': digitalWrite(LED_B, HIGH); blueFlashOffAt = millis() + 300; break;
    case '?': printHelp(); break;
    default: break;   // 換行或其他字元忽略
  }
}

// 板上揮拍偵測：在 LOOKBACK 時間窗內找最遠點，若目前距離比它近 SWING_DROP_CM 以上就算揮拍
// 防誤判：超音波有時會收到旁邊或後方物體的回波，距離在一筆之內跳 30–50 cm，
// 舊版會把這種跳變當成 1000+ cm/s 的揮拍。現在要求「連續、平順地靠近」才算：
//   1. 時間窗內沒有量不到（-1）的資料
//   2. 從最遠點到現在至少 SWING_MIN_STEPS 段，每段縮短不超過 SWING_MAX_STEP_CM，且不能明顯變遠
//   3. 推進速度不超過 SWING_MAX_SPEED
bool detectSwing(unsigned long now, float d, float* speedOut) {
  swingRejectReason = 0;
  if (d < 0) { lastInvalidMs = now; return false; }
  ringD[ringHead] = d; ringT[ringHead] = now;
  ringHead = (ringHead + 1) % RING;
  if (ringCount < RING) ringCount++;
  if (now - lastSwingMs < SWING_COOLDOWN_MS) return false;

  float maxD = -1; unsigned long maxT = now; int maxK = 0;
  for (int k = 1; k <= ringCount; k++) {
    int i = (ringHead - k + RING) % RING;
    if (now - ringT[i] > SWING_LOOKBACK_MS) break;
    if (ringD[i] <= SWING_START_MAX_CM && ringD[i] > maxD) { maxD = ringD[i]; maxT = ringT[i]; maxK = k; }
  }
  float drop = maxD - d;
  if (maxD <= 0 || drop < SWING_DROP_CM) return false;

  unsigned long dt = now - maxT; if (dt < 16) dt = 16;
  float speed = drop / dt * 1000.0f;   // cm/s

  // 從最遠點（k = maxK）一路檢查到現在（k = 1）；第 k 筆 = 往回數第 k 筆，k = 1 是現在
  const char* reason = 0;
  if (lastInvalidMs && now - lastInvalidMs <= dt + SAMPLE_MS) reason = "期間有量不到的資料";
  else if (speed > SWING_MAX_SPEED) reason = "速度過高";
  else {
    for (int k = maxK; k > 1 && !reason; k--) {
      float a = ringD[(ringHead - k + RING) % RING];       // 較舊
      float b = ringD[(ringHead - k + 1 + RING) % RING];   // 較新
      if (a - b > SWING_MAX_STEP_CM) reason = "單筆距離跳變過大";
      else if (b - a > SWING_BACK_TOL_CM) reason = "距離忽遠忽近";
    }
  }
  if (!reason) {
    // 還沒累積到 SWING_MIN_STEPS 段、或最近幾段在變遠：先不判定，等下一筆
    //（快速殺球第一筆就縮短 15 cm 時，下一筆通常就會成立）
    // 註：中位數濾波在移動中偶爾連續輸出相同值，所以只要求「沒有變遠」，不要求每段都縮短
    if (maxK - 1 < SWING_MIN_STEPS) return false;
    for (int k = SWING_MIN_STEPS + 1; k > 1; k--) {
      float a = ringD[(ringHead - k + RING) % RING];
      float b = ringD[(ringHead - k + 1 + RING) % RING];
      if (a - b < 0.0f) return false;
    }
  }
  if (reason) {
    swingRejectReason = reason; swingRejectSpeed = speed;
    lastSwingMs = now;   // 同一次跳變不要連續報好幾次
    return false;
  }

  *speedOut = speed;
  lastSwingMs = now;
  return true;
}

#if USE_MQTT
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (length > 0) handleCommand((char)payload[0]);
}

void mqttEnsure(unsigned long now) {
  if (!wifiOk || mqtt.connected()) return;
  if (now - lastMqttTry < MQTT_RETRY_MS && lastMqttTry != 0) return;
  lastMqttTry = now;
  // 注意：connect() 會阻塞到連上或逾時，期間暫停量測（只在斷線時發生）
  if (mqtt.connect("uspong-" DEVICE_ID, T_STATUS, 0, true, "offline")) {
    mqtt.publish(T_STATUS, "online", true);
    mqtt.subscribe(T_CMD);
    Serial.println("# MQTT 已連線 " DEVICE_ID);
  } else {
    Serial.print("# MQTT 連線失敗 rc="); Serial.println(mqtt.state());
  }
}

void mqttAddSample(float d) {
  char s[12]; fmt1(s, sizeof s, d);
  if (distLen + (int)strlen(s) + 2 >= (int)sizeof distBuf) return;   // 緩衝滿了就丟（不會發生在 100 ms 內）
  distLen += snprintf(distBuf + distLen, sizeof distBuf - distLen, "%s%s", distLen ? "," : "", s);
}

void mqttFlush(unsigned long now) {
  if (now - lastMqttPub < MQTT_PUB_MS) return;
  lastMqttPub = now;
  if (distLen == 0 || !mqtt.connected()) { distLen = 0; return; }
  char msg[128];
  snprintf(msg, sizeof msg, "{\"t\":%lu,\"d\":[%s]}", now, distBuf);
  mqtt.publish(T_DIST, msg);
  distLen = 0;
}
#endif

// ───────── setup / loop ─────────
void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(LED_G, LOW);
  digitalWrite(LED_B, LOW);
  delay(200);
  printHelp();

#if USE_MQTT
  for (int i = 0; i < 3 && !wifiOk; i++) {
    Serial.print("# Wi-Fi 連線中："); Serial.println(ssid);
    wifiOk = (WiFi.begin(ssid, pass) == WL_CONNECTED);
  }
  if (wifiOk) {
    Serial.print("# Wi-Fi OK, IP="); Serial.println(WiFi.localIP());
    // Ameba 的 WiFiClient 預設是阻塞模式，PubSubClient 等 CONNACK 時會卡在讀取；
    // 官方 MQTT_Basic 範例在連線前都會先切到非阻塞模式
    wifiClient.setNonBlockingMode();
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(mqttCallback);
    mqtt.setSocketTimeout(5);   // 預設 60 s：連不上時量測會停 1 分鐘，改 5 s 讓失敗訊息快點出來
  } else {
    Serial.println("# Wi-Fi 連不上，只使用 USB 序列埠");
  }
#endif
}

void loop() {
  while (Serial.available()) handleCommand((char)Serial.read());

  unsigned long now = millis();

#if USE_MQTT
  if (wifiOk) { mqttEnsure(now); mqtt.loop(); }
#endif

  // LED 定時關閉；藍燈：量不到距離超過 0.5 秒就恆亮
  if (greenOffAt && now >= greenOffAt) { digitalWrite(LED_G, LOW); greenOffAt = 0; }
  if (blueFlashOffAt && now >= blueFlashOffAt) blueFlashOffAt = 0;
  bool noEcho = (now - lastValidMs > 500);
  digitalWrite(LED_B, (noEcho || blueFlashOffAt) ? HIGH : LOW);

  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;

  float cm = readDistanceCm();
  float out = cm;
  lastRaw = cm;
  if (cm > 0) lastValidMs = now;

#if USE_MEDIAN
  if (cm > 0) {
    hist[hidx] = cm;
    hidx = (hidx + 1) % 3;
    if (hist[0] > 0 && hist[1] > 0 && hist[2] > 0) {
      out = median3(hist[0], hist[1], hist[2]);
    }
  }
#endif

  // 量測測試統計（用濾波後的值，與遊戲實際使用的資料一致）
  if (testLeft > 0) {
    testN++;
    if (out > 0) {
      testValid++;
      double delta = out - testMean;
      testMean += delta / testValid;
      testM2 += delta * (out - testMean);
      if (out < testMin) testMin = out;
      if (out > testMax) testMax = out;
    }
    if (--testLeft == 0) finishTest();
  }

  float speed = 0;
  bool swing = detectSwing(now, out, &speed);
  if (swing) {
    lastSwingSpeed = speed;
    digitalWrite(LED_G, HIGH);
    if (!greenOffAt || greenOffAt < now + 100) greenOffAt = now + 100;
  }

  if (mode == MODE_GAME) {
    Serial.print("D,");
    Serial.println(out, 1);
    if (swing) { Serial.print("S,"); Serial.println((int)speed); }
  } else {
    if (swing) {
      Serial.print("★ 偵測到揮拍！推進速度 "); Serial.print((int)speed); Serial.println(" cm/s");
    } else if (swingRejectReason) {
      Serial.print("☆ 忽略疑似誤判 "); Serial.print((int)swingRejectSpeed);
      Serial.print(" cm/s（"); Serial.print(swingRejectReason); Serial.println("）");
    }
    if (testLeft == 0 && now - lastTextMs >= 200) {   // 每 0.2 秒印一行，測試中暫停
      lastTextMs = now;
      Serial.print("距離 ");
      if (out < 0) Serial.print("  --  "); else Serial.print(out, 1);
      Serial.print(" cm | 原始 ");
      if (lastRaw < 0) Serial.print("--"); else Serial.print(lastRaw, 1);
      Serial.print(" cm | 狀態：");
      Serial.println(zoneName(out));
    }
  }

#if USE_MQTT
  if (wifiOk) {
    mqttAddSample(out);
    if (swing && mqtt.connected()) {
      char msg[64];
      snprintf(msg, sizeof msg, "{\"t\":%lu,\"swing\":%d}", now, (int)speed);
      mqtt.publish(T_EVENT, msg);
    }
    mqttFlush(now);
  }
#endif
}
