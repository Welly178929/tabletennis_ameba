# 超音波桌球：發球機挑戰（AMB82-MINI + HC-SR04）

第一視角桌球遊戲。拍子對準超音波感測器，球飛到面前時往前推就能回擊。
感測資料可以透過 Wi-Fi + MQTT 送到 Web Dashboard，並有 AI 教練根據揮拍資料找出弱點、自動調整難度與時間補償。

```
ameba_pingpong/
├─ ultrasonic_pong_sensor/ultrasonic_pong_sensor.ino   ← 燒進 AMB82-MINI
├─ game/index.html                                     ← 遊戲（Chrome / Edge 開啟）
├─ dashboard/index.html                                ← Web Dashboard + 測試記錄工具
└─ docs/
   ├─ wiring.svg / wiring.png                          ← 接線圖
   └─ report.md                                        ← 實作報告草稿
```

| 功能 | 使用的介面 / 技術 |
|---|---|
| 觸發超音波（Trig） | GPIO Digital Output（pin 2 / PF7） |
| 讀取回波時間（Echo） | GPIO Digital Input + `pulseIn()`（pin 1 / PF6，經分壓） |
| 回擊 / 漏接燈號、沒對準警示 | GPIO Digital Output（板載 LED_G / LED_B） |
| 資料傳到電腦 | USB 序列埠 115200 bps（Web Serial） |
| 資料上雲 | Wi-Fi + MQTT（加分項，選用） |

## 1. 接線

![接線圖](docs/wiring.png)

| HC-SR04 | AMB82-MINI |
|---|---|
| VCC | V_USB（板上絲印，即 USB 的 5V；不要接 VDD33） |
| GND | GND（一定要共地） |
| Trig | pin 2（PF7） |
| Echo | **經分壓**接 pin 1（PF6）：Echo → 1kΩ → pin 1，pin 1 → 2kΩ → GND |

> Echo 輸出 5V，AMB82-MINI 的 GPIO 是 3.3V，直接接可能會傷到板子，一定要分壓（5V × 2k/3k ≈ 3.33V）。
> 如果模組是 3.3V 版本（HC-SR04P / RCWL-9610），VCC 接 3V3，就不用分壓。
> pin 1 / 2 只有 PWM / SPI1 功能，不會和 UART、I²C、LOG 序列埠衝突。

## 2. 燒錄 AMB82-MINI

1. Arduino IDE → 偏好設定 → 額外的開發板管理員網址加入：
   `https://github.com/Ameba-AIoT/ameba-arduino-pro2/raw/main/Arduino_package/package_realtek_amebapro2_index.json`
2. 開發板管理員搜尋 **AmebaPro2** 並安裝，開發板選 **AMB82-MINI**。
   （不需要另外安裝函式庫：Wi-Fi 與 MQTT〔PubSubClient〕都內建在 AmebaPro2 套件裡）
3. 打開 `ultrasonic_pong_sensor.ino`。要用 MQTT 的話，先改檔案上方的設定（見第 5 節）。
4. 進入燒錄模式：**按住 UART DOWNLOAD 鍵 → 按一下 RESET → 放開 UART DOWNLOAD**，然後按上傳。
5. 上傳完成後按一下 RESET 執行程式。

也可以用 arduino-cli：

```
arduino-cli compile -b realtek:AmebaPro2:Ameba_AMB82-MINI ultrasonic_pong_sensor
arduino-cli upload  -b realtek:AmebaPro2:Ameba_AMB82-MINI -p COM5 ultrasonic_pong_sensor
```

## 3. 用 Serial Monitor 檢查感測器（115200）

開機後預設是**遊戲模式**，會看到 `D,47.3` 這種機器格式。在 Serial Monitor 輸入指令（一個字母，按送出）：

| 指令 | 功能 |
|---|---|
| `v` | 文字模式：每 0.2 秒顯示「距離 / 原始值 / 狀態（擊球區、待機區…）」，揮拍會顯示 ★ 和速度 |
| `g` | 回到遊戲模式（網頁連線時會自動送出） |
| `t` | 量測測試：連續 100 筆，輸出有效率、平均、標準差、最小、最大值 |
| `h` / `m` | 綠燈 / 藍燈亮 0.3 秒（測試 LED） |
| `?` | 顯示說明 |

輸出格式：`D,<cm>` 距離（-1 = 量不到）、`S,<cm/s>` 板上偵測到揮拍、`#` 開頭為說明文字。

LED：**綠燈**＝偵測到揮拍（閃 0.1 秒）、遊戲回擊成功（0.3 秒）；**藍燈**＝超過 0.5 秒量不到距離（拍子沒對準）、遊戲漏接（0.3 秒）。

> 確認完**一定要關掉 Serial Monitor**，否則網頁無法連線（同一個 COM 埠一次只能給一個程式用）。

## 4. 開始玩

1. 用**電腦版 Chrome 或 Edge** 開 `game/index.html`。
   如果按「連接」沒有反應，改在專案資料夾執行 `python -m http.server 8000`，再開 http://localhost:8000/game/。
2. 右下角「⚙ 感測器」→「連接 AMB82-MINI」→ 選擇板子的 COM 埠。
3. 選單 →「校正」：
   - **待機距離**：拍子放在準備位置不動 2 秒
   - **延遲校正**：跟著嗶聲揮 8 下（**這步驟對手感影響最大**）
4. 選關卡開始玩。沒接硬體時：`Space` 輕推、`F` 殺球、`Esc` 回選單。

### 遊戲規則

- **時機**：球到達擊球點（光圈縮到最小）時揮拍。±60 ms 是 Perfect，±150 ms 是 Good，超出範圍就出界。
- **落點**：早揮偏左、晚揮偏右。揮得越快，球打得越深，分數也越高（力道 ≥60% 算「殺球」）。
- **Combo**：每連續 5 球，分數倍率 +0.5。
- 第 1–5 關 3 條命、AI 教練關 5 條命，依回擊率給 1–3 顆星。排行榜存在這台電腦的瀏覽器裡。

| 關卡 | 內容 |
|---|---|
| 1 暖身 | 慢速直球 |
| 2 加速 | 球速逐漸變快 |
| 3 變化球 | 落點、高度、速度隨機 |
| 4 打靶 | 用時機控制左右、用力道控制深淺，打中黃色目標 +300 |
| 5 Boss | 快慢球交錯，沒有提示光圈，共 20 球 |
| 6 AI 教練 | AI 依你的揮拍資料挑球路、調球速、修正延遲補償，賽後給分析與建議 |

### AI 教練怎麼運作

1. **觀察**：每顆球記錄球路類型、是否接到、揮拍時間誤差（ms）與力道（由感測器距離變化速度算出）。
2. **判斷**：6 種球路（慢速高吊、中速直球、快速平擊、彈地加速、無提示、飄球）各用一個 Beta 分布估計「你接得到的機率」，每球後做貝氏更新。
3. **行動**：
   - 發球前用 **Thompson Sampling** 從每個分布抽樣，挑最可能是弱點的球路（資料少的球路也會被探索到）；連續失誤 2 球時改發你最有把握的球。
   - 用**階梯法**調球速：最近 6 球命中率 > 75% 加快、< 55% 放慢。
   - 每 5 次揮拍，若時間誤差中位數偏離超過 20 ms，**自動修正**一半的延遲補償。
4. AI 的記憶存在瀏覽器（每局開始打 7 折），右下角面板可「重置 AI 記憶」。

## 5. Web Dashboard 與 MQTT（加分項）

### 韌體設定

`ultrasonic_pong_sensor.ino` 上方：

```cpp
#define USE_MQTT 1
char ssid[] = "你的 Wi-Fi 名稱";      // AMB82-MINI 支援 2.4G / 5G
char pass[] = "你的 Wi-Fi 密碼";
#define DEVICE_ID "team01"            // 改成你們的組別，避免和別組撞 topic
```

預設 Broker 是公共測試用的 `broker.emqx.io`（資料是公開的，不要傳個人資料）。

| Topic | 方向 | 內容 |
|---|---|---|
| `uspong/<ID>/dist` | 板子 → 雲 | `{"t":毫秒,"d":[47.3,47.1,46.9,46.8]}`，約每 120 ms 一包（4 筆） |
| `uspong/<ID>/event` | 板子 → 雲 | `{"t":毫秒,"swing":235}` 偵測到揮拍 |
| `uspong/<ID>/status` | 板子 → 雲 | `online` / `offline`（retained + Last Will） |
| `uspong/<ID>/cmd` | 雲 → 板子 | 一個字母，同序列埠指令（例如 `h` 讓綠燈亮） |

> 玩遊戲時 MQTT 斷線重連會讓量測暫停一下，比賽 / 錄影時若網路不穩可改回 `USE_MQTT 0`。

### Dashboard

用瀏覽器開 `dashboard/index.html`（手機也可以，選 MQTT 模式）：

- 即時距離、狀態分區、取樣率、有效率、近 1 秒標準差、揮拍次數
- 最近 10 秒距離曲線（含揮拍標記、量不到的點）
- 揮拍事件紀錄、遠端控制板載 LED
- **測試記錄**：輸入測試條件與實際距離 → 收集 N 筆 → 自動算平均、標準差、誤差，可匯出 CSV（報告用）

資料來源可選 **MQTT**（遠端）或 **USB 序列埠**（不需 Wi-Fi，但不能和遊戲同時開）。

## 調整手感（遊戲右下角面板）

| 狀況 | 調整方式 |
|---|---|
| 揮了沒反應 | 降低「揮拍門檻」、加大「偵測時間窗」，或重新量待機距離 |
| 沒揮也被判定揮拍 | 提高「揮拍門檻」，並確認拍子正對感測器、周圍沒有雜物 |
| 總是被判「太慢」 | 重做延遲校正，或手動把「感測器延遲補償」調高 |
| 太難 / 太簡單 | 調整 Good / Perfect 判定範圍 |

面板裡的距離曲線會即時顯示感測器讀數，橘色直線代表偵測到揮拍，可以用來確認偵測是否正常。

## 小技巧

- 用硬紙板或真的桌球拍，反射比用手穩定很多。
- 感測器的偵測角度約 15°，拍面要正對感測器、直直往前推。
- 想降低延遲，可以在 `.ino` 把 `USE_MEDIAN` 改成 0（數值會比較跳）。
