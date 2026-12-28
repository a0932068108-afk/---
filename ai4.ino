#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

// ==========================================
// 1. Wi-Fi 與系統版本設定
// ==========================================
const char* ssid = "X";                  // Wi-Fi 名稱 (SSID)
const char* password = "12345678";       // Wi-Fi 密碼

const char* VERSION = "ESP32-AI-V3.3";   // 韌體版本名稱，用於序列埠與 /version 路由顯示

// ==========================================
// 2. HC-SR04 超音波感測器設定
// ==========================================
#define TRIG_PIN 3                       // 超音波發射腳位 (Trigger)
#define ECHO_PIN 4                       // 超音波接收腳位 (Echo)

const float DANGER_CM = 30.0;            // 危險距離門檻（公分）
const float WARNING_CM = 15.0;           // 警告距離門檻（公分）※註：請見文末的邏輯提醒

// ==========================================
// 3. 攝影機模組硬體腳位定義 (適用 ESP32-S3 系列攝影機板)
// ==========================================
#define PWDN_GPIO_NUM  -1                // 電源控制腳位 (-1 代表未使用)
#define RESET_GPIO_NUM -1                // 重置腳位 (-1 代表未使用)
#define XCLK_GPIO_NUM  10                // 外部時脈腳位
#define SIOD_GPIO_NUM  40                // I2C (SCCB) 資料腳位 (SDA)
#define SIOC_GPIO_NUM  39                // I2C (SCCB) 時脈腳位 (SCL)

// 攝影機 8-bit 影像資料匯流排 (D0~D7 對應 Y2~Y9)
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15

// 影像同步控制腳位
#define VSYNC_GPIO_NUM 38                // 垂直同步 (幀同步)
#define HREF_GPIO_NUM  47                // 水平參考 (行同步)
#define PCLK_GPIO_NUM  13                // 像素時脈

// ==========================================
// 4. 系統全域變數
// ==========================================
WebServer server(80);                    // 建立 HTTP 網頁伺服器，監聽標準 80 埠

float currentDistance = -1;              // 最新測得的距離（公分），-1 代表無效或異常
int warningLevel = -1;                   // 危險等級：-1=異常, 0=安全, 1=注意, 2=危險

bool cameraReady = false;                // 攝影機是否成功初始化
bool serverStarted = false;              // 網頁伺服器是否已啟動
bool wasConnected = false;               // 記錄上一次檢查時的 Wi-Fi 連線狀態（用於偵測斷線/重連）

// 非阻塞式計時器變數（搭配 millis() 使用，避免使用 delay() 卡住主程式）
unsigned long lastMeasure = 0;           // 上次觸發超音波測距的時間
unsigned long lastSample = 0;            // 上次更新距離資料的時間（用於計算資料新鮮度 age_ms）
unsigned long lastReconnect = 0;         // 上次嘗試重連 Wi-Fi 的時間
unsigned long lastPrint = 0;             // 上次在序列埠印出系統狀態的時間

// ==========================================
// 5. 超音波距離測量函式
// ==========================================
float getDistance() {
  // 確保 TRIG 腳位先處於低電位 2 微秒
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  // 發送 10 微秒的高電位脈衝，觸發超音波發射
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // 測量 ECHO 腳位維持高電位的時間（微秒），逾時設為 30000us (約 5 公尺)
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);

  // 若逾時未收到回波，回傳 -1 代表無效
  if (duration == 0) {
    return -1;
  }

  // 距離計算：聲速約 0.0343 cm/us，因聲音往返所以除以 2
  float d = duration * 0.0343f / 2.0f;

  // 過濾超出 HC-SR04 有效測量範圍 (2cm ~ 400cm) 的雜訊
  if (d < 2 || d > 400) {
    return -1;
  }

  // 四捨五入至小數點後第一位
  return roundf(d * 10.0f) / 10.0f;
}

// ==========================================
// 6. 危險等級判斷與感測器定時更新
// ==========================================
int getLevel(float d) {
  if (d < 0) {
    return -1;                           // 感測器異常或無效數值
  }

  if (d < DANGER_CM) {
    return 2;                            // 危險等級 (2)
  }

  if (d <= WARNING_CM) {
    return 1;                            // 注意等級 (1)
  }

  return 0;                              // 安全等級 (0)
}

// 每 100 毫秒 (10Hz) 更新一次距離與危險等級
void updateSensor() {
  if (millis() - lastMeasure >= 100) {
    lastMeasure = millis();
    currentDistance = getDistance();
    warningLevel = getLevel(currentDistance);
    lastSample = millis();
  }
}

// ==========================================
// 7. 攝影機初始化函式
// ==========================================
bool initCamera() {
  camera_config_t config = {};

  // 設定 LEDC 時脈通道與計時器
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  // 綁定資料腳位與控制腳位
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  // 影像參數設定：20MHz 時脈、JPEG 格式、320x240 (QVGA) 解析度
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_QVGA;
  config.jpeg_quality = 18;              // 數值越小畫質越高（範圍 0~63），18 為流暢與畫質的平衡點

  // 根據開發板是否具備外部 PSRAM 決定影像緩衝區配置
  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;                 // 雙緩衝區，提升擷取效率
    config.grab_mode = CAMERA_GRAB_LATEST; // 永遠取得最新畫面，減少延遲
    Serial.println("PSRAM 已啟用");
  } else {
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;                 // 單緩衝區，節省內部記憶體
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    Serial.println("未偵測到 PSRAM");
  }

  // 執行攝影機初始化
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera failed: 0x%x\n", err);
    return false;
  }

  Serial.println("攝影機初始化成功");
  return true;
}

// ==========================================
// 8. 無障礙網頁 HTML + CSS (儲存在 Flash 的 PROGMEM 以節省 RAM)
//    特點：高對比配色、大尺寸按鈕、支援螢幕閱讀器 (ARIA Live Regions)
// ==========================================
const char webpage[] PROGMEM = R"PAGE(
<!DOCTYPE html>
<html lang="zh-Hant-TW">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>智慧行走輔助</title>
<style>
/* 基本版面與無障礙大字體設定 */
* { box-sizing: border-box; }
body {
  margin: 0; padding: 16px;
  background: #ffffff; color: #142438;
  font-family: Arial, "Microsoft JhengHei", sans-serif;
  font-size: 20px; line-height: 1.7;
}
main { max-width: 680px; margin: auto; }
h1 { text-align: center; font-size: 2rem; margin: 12px 0; }
h2 { font-size: 1.4rem; }
p { overflow-wrap: anywhere; }
.subtitle { text-align: center; color: #334155; }

/* 卡片與大尺寸操作按鈕 */
.card {
  background: #f1f5f9; border: 2px solid #cbd5e1;
  border-radius: 18px; padding: 20px; margin: 20px 0;
}
button {
  display: block; width: 100%; min-height: 76px;
  padding: 22px 12px; margin: 14px 0;
  border: 3px solid transparent; border-radius: 16px;
  font-size: 1.5rem; font-weight: bold; line-height: 1.5; cursor: pointer;
}
.start { background: #166534; color: white; }
.read { background: #174ea6; color: white; }
.stop { background: #b91c1c; color: white; }
.secondary { background: #334155; color: white; font-size: 1.15rem; }
button:active { filter: brightness(0.85); }

/* 鍵盤或螢幕閱讀器聚焦時的高對比外框 */
button:focus-visible, summary:focus-visible, select:focus-visible, input:focus-visible, a:focus-visible {
  outline: 4px solid #a16207; outline-offset: 5px;
}

/* 狀態列、路況文字與距離數字樣式 */
.state {
  text-align: center; font-size: 1.3rem; font-weight: bold;
  padding: 18px; border-radius: 12px; background: #e2e8f0; color: #142438;
}
.road {
  font-size: 1.4rem; font-weight: bold; background: white;
  border: 2px solid #64748b; padding: 18px; border-radius: 14px;
}
.distance { font-size: 2.2rem; font-weight: bold; text-align: center; margin: 10px; }

/* 折疊選單（設定與監控畫面） */
details { border: 2px solid #94a3b8; border-radius: 14px; margin: 20px 0; overflow: hidden; }
summary { min-height: 64px; padding: 18px; font-size: 1.2rem; font-weight: bold; cursor: pointer; background: #e2e8f0; }
.detailBody { padding: 20px; }
.option {
  display: flex; align-items: center; gap: 16px; min-height: 60px;
  margin: 14px 0; padding: 12px; border: 1px solid #94a3b8; border-radius: 12px;
}
input[type="checkbox"] { width: 30px; height: 30px; flex-shrink: 0; accent-color: #174ea6; }
select {
  width: 100%; min-height: 56px; padding: 10px; font-size: 1.15rem;
  color: #142438; background: white; border: 2px solid #64748b;
  border-radius: 10px; margin: 10px 0 20px;
}
canvas { display: block; width: 100%; height: auto; background: #000; border-radius: 12px; }
.objects { white-space: pre-line; }
.small { font-size: 0.9rem; color: #334155; }
a { display: block; min-height: 48px; color: #174ea6; padding: 8px 0; }

/* 僅供螢幕閱讀器讀取、視覺上隱藏的樣式 (Screen Reader Only) */
.sr-only {
  position: absolute; width: 1px; height: 1px; padding: 0; margin: -1px;
  overflow: hidden; clip: rect(0,0,0,0); white-space: nowrap; border: 0;
}
</style>
</head>
<body>
<main>
<header>
<h1>智慧行走輔助</h1>
<p class="subtitle">AI 路況辨識與語音警報</p>
</header>

<!-- 螢幕閱讀器專用通知區域：polite 用於一般通知，alert 用於緊急插播 -->
<div id="screenNotice" class="sr-only" role="status" aria-live="polite" aria-atomic="true"></div>
<div id="screenUrgent" class="sr-only" role="alert" aria-atomic="true"></div>

<!-- 系統運作狀態橫幅 -->
<div id="systemState" class="state">系統待命</div>

<!-- 三個主要操作按鈕 -->
<section aria-label="主要操作">
<button id="startAll" type="button" class="start">開始智慧輔助</button>
<button id="readRoad" type="button" class="read">朗讀目前路況</button>
<button id="stopAll" type="button" class="stop">停止智慧輔助</button>
</section>

<!-- 路況資訊卡片 -->
<section class="card" aria-labelledby="roadTitle">
<h2 id="roadTitle">目前路況</h2>
<p id="roadMessage" class="road">尚未啟動智慧輔助</p>
<p>前方超音波測量距離</p>
<div id="distance" class="distance">尚無資料</div>
<p id="lastVoice" class="small">尚未播報</p>
</section>

<!-- 無障礙設定折疊區 -->
<details>
<summary>語音與無障礙設定</summary>
<div class="detailBody">
<label for="voiceMode">語音播報模式</label>
<select id="voiceMode">
  <option value="speech">系統中文語音</option>
  <option value="reader">VoiceOver 或 TalkBack</option>
</select>
<p class="small">如果已經開啟手機螢幕閱讀器，可以選擇第二種模式。</p>

<label for="speechRate">系統語音速度</label>
<select id="speechRate">
  <option value="0.7">慢速</option>
  <option value="0.85">稍慢</option>
  <option value="1" selected>正常</option>
  <option value="1.2">稍快</option>
  <option value="1.5">快速</option>
</select>

<label class="option"><input id="voice" type="checkbox" checked>自動語音播報</label>
<label class="option"><input id="sound" type="checkbox" checked>聲音警報</label>
<label class="option"><input id="vibration" type="checkbox" checked>手機震動警報</label>
<label class="option"><input id="describe" type="checkbox" checked>播報物體名稱及方向</label>

<button id="testVoice" type="button" class="secondary">測試語音功能</button>
<p id="support" class="small"></p>
</div>
</details>

<!-- 攝影機與工程監控折疊區（預設收合以減少繪圖負擔與干擾） -->
<details id="monitor">
<summary>攝影機及系統監控</summary>
<div class="detailBody">
<h2>即時攝影機</h2>
<canvas id="cameraCanvas" width="320" height="240" aria-hidden="true"></canvas>
<p id="cameraState">攝影機待命</p>

<h2>AI 物體辨識畫面</h2>
<canvas id="aiCanvas" width="320" height="240" aria-hidden="true"></canvas>

<h2>AI 辨識結果</h2>
<p id="objects" class="objects">尚未辨識</p>
<p id="aiState">AI 尚未啟動</p>
<p id="aiTime">運算時間：--</p>
<p id="systemInfo">等待系統資料</p>

<!-- 工程除錯用的直接測試連結 -->
<a href="/capture">測試攝影機單張照片</a>
<a href="/distance">測試距離感測器</a>
<a href="/version">檢查系統版本</a>
</div>
</details>

<footer>
<p class="small">
  ESP32-AI-V3.3 無障礙版本。本系統為研究原型，不能取代導盲杖。
  網頁切換背景或手機鎖定時，輔助功能可能停止運作。
</p>
</footer>
</main>
<script src="/script.js"></script>
</body>
</html>
)PAGE";

// ==========================================
// 9. 前端 JavaScript：基本變數與畫布設定
// ==========================================
const char javascript[] PROGMEM =

// 簡化取得 DOM 元素的函式
"const el = id => document.getElementById(id);\n"

// 畫面顯示用的 Canvas（攝影機即時畫面、AI 畫框畫面）
"const cameraCanvas = el('cameraCanvas');\n"
"const cameraCtx = cameraCanvas.getContext('2d');\n"
"const aiCanvas = el('aiCanvas');\n"
"const aiCtx = aiCanvas.getContext('2d');\n"

// 背景處理用的隱藏 Canvas（raw 存最新影像，snapshot 供 AI 辨識避免讀寫衝突）
"const raw = document.createElement('canvas');\n"
"const rawCtx = raw.getContext('2d');\n"
"const snapshot = document.createElement('canvas');\n"
"const snapCtx = snapshot.getContext('2d');\n"

// 系統運作狀態與非同步任務版本控制（generation / frameEpoch 用於防止舊請求覆蓋新狀態）
"let running = false;\n"
"let model = null;\n"
"let modelPromise = null;\n"
"let aiStatus = 'idle';\n"
"let generation = 0;\n"
"let frameEpoch = 0;\n"

// 感測器與時間戳記狀態（level: -2=斷線, -1=感測異常, 0=安全, 1=注意, 2=危險）
"let distance = -1;\n"
"let level = -2;\n"
"let lastResponse = 0;\n"
"let lastFrame = 0;\n"
"let lastDetection = 0;\n"
"let detectedObjects = [];\n"

// Web Audio API 蜂鳴器物件
"let audio = null;\n"
"let oscillator = null;\n"
"let gain = null;\n"

// 警報節奏與語音防洗版控制變數
"let phaseStart = Date.now();\n"
"let lastVibration = 0;\n"
"let lastVoiceKey = '';\n"
"let lastVoiceTime = 0;\n"
"let lastVoiceLevel = -99;\n"
"let noticeTimer = null;\n"
"let activeSpeech = null;\n"

// AI 辨識間隔 (1秒) 與辨識結果最長有效時間 (2.5秒)
"const AI_INTERVAL = 1000;\n"
"const MAX_AI_AGE = 2500;\n"

// 偵測瀏覽器是否支援語音合成與手機震動 API
"const hasSpeech = 'speechSynthesis' in window;\n"
"const hasVibration = typeof navigator.vibrate==='function';\n"

// ==========================================
// 10. COCO-SSD 80 種預設物體的繁體中文對照表
// ==========================================
"const names = {\n"
" 'person':'人物',\n"
" 'bicycle':'腳踏車',\n"
" 'car':'汽車',\n"
" 'motorcycle':'機車',\n"
" 'airplane':'飛機',\n"
" 'bus':'公車',\n"
" 'train':'火車',\n"
" 'truck':'卡車',\n"
" 'boat':'船',\n"
" 'traffic light':'紅綠燈',\n"
" 'fire hydrant':'消防栓',\n"
" 'stop sign':'停止標誌',\n"
" 'parking meter':'停車計費器',\n"
" 'bench':'長椅',\n"
" 'bird':'鳥',\n"
" 'cat':'貓',\n"
" 'dog':'狗',\n"
" 'horse':'馬',\n"
" 'sheep':'羊',\n"
" 'cow':'牛',\n"
" 'elephant':'大象',\n"
" 'bear':'熊',\n"
" 'zebra':'斑馬',\n"
" 'giraffe':'長頸鹿',\n"
" 'backpack':'背包',\n"
" 'umbrella':'雨傘',\n"
" 'handbag':'手提包',\n"
" 'tie':'領帶',\n"
" 'suitcase':'行李箱',\n"
" 'frisbee':'飛盤',\n"
" 'skis':'滑雪板',\n"
" 'snowboard':'滑雪單板',\n"
" 'sports ball':'球',\n"
" 'kite':'風箏',\n"
" 'baseball bat':'棒球棒',\n"
" 'baseball glove':'棒球手套',\n"
" 'skateboard':'滑板',\n"
" 'surfboard':'衝浪板',\n"
" 'tennis racket':'網球拍',\n"
" 'bottle':'瓶子',\n"
" 'wine glass':'酒杯',\n"
" 'cup':'杯子',\n"
" 'fork':'叉子',\n"
" 'knife':'刀子',\n"
" 'spoon':'湯匙',\n"
" 'bowl':'碗',\n"
" 'banana':'香蕉',\n"
" 'apple':'蘋果',\n"
" 'sandwich':'三明治',\n"
" 'orange':'橘子',\n"
" 'broccoli':'花椰菜',\n"
" 'carrot':'紅蘿蔔',\n"
" 'hot dog':'熱狗',\n"
" 'pizza':'披薩',\n"
" 'donut':'甜甜圈',\n"
" 'cake':'蛋糕',\n"
" 'chair':'椅子',\n"
" 'couch':'沙發',\n"
" 'potted plant':'盆栽',\n"
" 'bed':'床',\n"
" 'dining table':'桌子',\n"
" 'toilet':'馬桶',\n"
" 'tv':'電視',\n"
" 'laptop':'筆記型電腦',\n"
" 'mouse':'滑鼠',\n"
" 'remote':'遙控器',\n"
" 'keyboard':'鍵盤',\n"
" 'cell phone':'手機',\n"
" 'microwave':'微波爐',\n"
" 'oven':'烤箱',\n"
" 'toaster':'烤麵包機',\n"
" 'sink':'洗手台',\n"
" 'refrigerator':'冰箱',\n"
" 'book':'書本',\n"
" 'clock':'時鐘',\n"
" 'vase':'花瓶',\n"
" 'scissors':'剪刀',\n"
" 'teddy bear':'泰迪熊',\n"
" 'hair drier':'吹風機',\n"
" 'toothbrush':'牙刷'\n"
"};\n"

// ==========================================
// 11. 具逾時保護 (3秒) 的網路請求函式
// ==========================================
"const request = async (url,type) => {\n"
" const controller = new AbortController();\n"
" const timer = setTimeout(() => controller.abort(),3000);\n"
" try {\n"
"   const r = await fetch(url,{\n"
"     cache:'no-store',\n"
"     signal:controller.signal\n"
"   });\n"
"   if(!r.ok) throw new Error('HTTP '+r.status);\n"
"   if(type==='json') return await r.json();\n"
"   return await r.blob();\n"
" } finally {\n"
"   clearTimeout(timer);\n"
" }\n"
"};\n"

// ==========================================
// 12. 動態從 CDN 載入 TensorFlow.js 與 COCO-SSD 輕量模型
// ==========================================
"const loadScript = url => new Promise((resolve,reject) => {\n"
" const s = document.createElement('script');\n"
" s.src = url;\n"
" const timer = setTimeout(() => {\n"
"   s.remove();\n"
"   reject(new Error('下載逾時'));\n"
" },30000);\n"
" s.onload = () => {\n"
"   clearTimeout(timer);\n"
"   resolve();\n"
" };\n"
" s.onerror = () => {\n"
"   clearTimeout(timer);\n"
"   s.remove();\n"
"   reject(new Error('下載失敗'));\n"
" };\n"
" document.head.appendChild(s);\n"
"});\n"

// 確保 AI 模型只會載入一次（使用 lite_mobilenet_v2 提升手機端推論速度）
"const ensureModel = async () => {\n"
" if(model) return model;\n"
" if(!modelPromise) {\n"
"   modelPromise = (async () => {\n"
"     if(!window.tf) {\n"
"       await loadScript('https://cdn.jsdelivr.net/npm/@tensorflow/tfjs@4.22.0/dist/tf.min.js');\n"
"     }\n"
"     if(!window.cocoSsd) {\n"
"       await loadScript('https://cdn.jsdelivr.net/npm/@tensorflow-models/coco-ssd@2.2.3');\n"
"     }\n"
"     await tf.ready();\n"
"     model = await cocoSsd.load({base:'lite_mobilenet_v2'});\n"
"     return model;\n"
"   })();\n"
" }\n"
" try {\n"
"   return await modelPromise;\n"
" } finally {\n"
"   modelPromise = null;\n"
" }\n"
"};\n"

// ==========================================
// 13. 中文語音合成 (Web Speech API) 與螢幕閱讀器通知
// ==========================================
// 透過更新 ARIA live region 讓 VoiceOver / TalkBack 朗讀訊息
"const readerSpeak = (message,urgent=false) => {\n"
" clearTimeout(noticeTimer);\n"
" el('screenNotice').textContent = '';\n"
" el('screenUrgent').textContent = '';\n"
" const target = urgent ? 'screenUrgent' : 'screenNotice';\n"
" noticeTimer = setTimeout(() => {\n"
"   if(!document.hidden) el(target).textContent = message;\n"
" },80);\n"
" el('lastVoice').textContent = '已送出閱讀器通知：'+message;\n"
"};\n"

// 立即中斷目前所有的語音與閱讀器通知
"const cancelSpeech = () => {\n"
" clearTimeout(noticeTimer);\n"
" el('screenNotice').textContent = '';\n"
" el('screenUrgent').textContent = '';\n"
" activeSpeech = null;\n"
" if(hasSpeech) speechSynthesis.cancel();\n"
"};\n"

// 統一的語音播報入口，依據使用者設定決定使用系統語音或螢幕閱讀器
"const speak = (message,urgent=false) => {\n"
" if(!message || document.hidden) return;\n"
" cancelSpeech();\n"

" if(el('voiceMode').value==='reader' || !hasSpeech) {\n"
"   readerSpeak(message,urgent);\n"
"   return;\n"
" }\n"

" const speech = new SpeechSynthesisUtterance(message);\n"
" speech.lang = 'zh-TW';\n"
" speech.rate = Number(el('speechRate').value);\n"
" speech.volume = 1;\n"
" speech.pitch = 1;\n"

" const voices = speechSynthesis.getVoices();\n"
" const zh = voices.find(v => v.lang.toLowerCase()==='zh-tw');\n"
" if(zh) speech.voice = zh;\n"

" activeSpeech = speech;\n"

" speech.onstart = () => {\n"
"   el('lastVoice').textContent = '正在播報：'+message;\n"
" };\n"

" speech.onend = () => {\n"
"   if(activeSpeech!==speech) return;\n"
"   activeSpeech = null;\n"
"   el('lastVoice').textContent = '最後播報：'+message;\n"
" };\n"

" speech.onerror = e => {\n"
"   if(activeSpeech!==speech) return;\n"
"   activeSpeech = null;\n"
"   if(e.error==='canceled' || e.error==='interrupted') return;\n"
"   readerSpeak('系統語音播放失敗。'+message,urgent);\n"
" };\n"

" speechSynthesis.speak(speech);\n"
"};\n"

// ==========================================
// 14. 手機震動控制
// ==========================================
"const vibrate = pattern => {\n"
" if(!hasVibration) return;\n"
" try { navigator.vibrate(pattern); } catch(e) {}\n"
"};\n"

// ==========================================
// 15. 初始化手機聲音警報 (使用 Web Audio API 產生正弦波提示音)
// ==========================================
"const startAudio = () => {\n"
" try {\n"
"   const AC = window.AudioContext || window.webkitAudioContext;\n"
"   if(!audio && AC) {\n"
"     audio = new AC();\n"
"     oscillator = audio.createOscillator();\n"
"     gain = audio.createGain();\n"
"     oscillator.type = 'sine';\n"
"     oscillator.frequency.value = 1200;\n"
"     gain.gain.value = 0;\n"
"     oscillator.connect(gain);\n"
"     gain.connect(audio.destination);\n"
"     oscillator.start();\n"
"   }\n"
"   if(audio) audio.resume().catch(console.log);\n"
" } catch(e) { console.log(e); }\n"
"};\n"

// 停止所有聲音、震動與語音輸出
"const stopOutput = () => {\n"
" if(gain && audio) {\n"
"   gain.gain.setTargetAtTime(0,audio.currentTime,0.01);\n"
" }\n"
" vibrate(0);\n"
" cancelSpeech();\n"
"};\n"

// ==========================================
// 16. 清除過期的 AI 辨識資料與畫布
// ==========================================
"const clearAI = () => {\n"
" detectedObjects = [];\n"
" lastDetection = 0;\n"
" el('objects').textContent = '目前無有效辨識資料';\n"
" aiCtx.clearRect(0,0,aiCanvas.width,aiCanvas.height);\n"
"};\n"

// ==========================================
// 17. 「開始智慧輔助」按鈕事件（解鎖音訊、載入 AI 模型、啟動系統）
// ==========================================
"el('startAll').onclick = async () => {\n"
" const token = ++generation;\n"
" running = true;\n"

" lastFrame = 0;\n"
" clearAI();\n"

" lastVoiceKey = '';\n"
" lastVoiceLevel = -99;\n"
" lastVoiceTime = 0;\n"
" phaseStart = Date.now();\n"

" aiStatus = 'loading';\n"
" el('systemState').textContent = '系統啟動中，正在載入 AI';\n"
" el('aiState').textContent = '正在載入 AI 模型';\n"

" startAudio();\n"
" if(el('vibration').checked) vibrate(100);\n"
" if(el('voice').checked) {\n"
"   speak('智慧輔助已啟動，正在載入 AI');\n"
" }\n"

" try {\n"
"   await ensureModel();\n"
"   if(!running || token!==generation) return;\n"
"   aiStatus = 'ready';\n"
"   el('aiState').textContent = 'AI 已就緒';\n"
"   el('systemState').textContent = '智慧輔助運作中';\n"
" } catch(e) {\n"
"   if(!running || token!==generation) return;\n"
"   aiStatus = 'failed';\n"
"   el('systemState').textContent = 'AI 異常，目前僅使用距離感測';\n"
"   el('aiState').textContent = 'AI 載入失敗：'+e.message;\n"
" }\n"
"};\n"

// ==========================================
// 18. 「停止智慧輔助」按鈕事件
// ==========================================
"el('stopAll').onclick = () => {\n"
" running = false;\n"
" generation++;\n"
" frameEpoch++;\n"
" aiStatus = 'idle';\n"
" lastFrame = 0;\n"

" stopOutput();\n"
" clearAI();\n"
" cameraCtx.clearRect(0,0,cameraCanvas.width,cameraCanvas.height);\n"

" el('cameraState').textContent = '攝影機已暫停';\n"
" el('aiState').textContent = 'AI 已停止';\n"
" el('systemState').textContent = '智慧輔助已停止';\n"
" el('roadMessage').textContent = '智慧輔助已停止，警報未啟用';\n"
" speak('智慧輔助已停止');\n"
"};\n"

// ==========================================
// 19. 攝影機影像擷取迴圈（定時向 ESP32 請求 /capture）
// ==========================================
"const readImage = url => new Promise((resolve,reject) => {\n"
" const img = new Image();\n"
" img.onload = () => resolve(img);\n"
" img.onerror = () => reject(new Error('圖片解碼失敗'));\n"
" img.src = url;\n"
"});\n"

"const cameraLoop = async () => {\n"
" let url = null;\n"
" const token = generation;\n"

" try {\n"
"   if(!running || document.hidden) return;\n"

"   const capturedAt = Date.now();\n"
"   const blob = await request('/capture','blob');\n"
"   url = URL.createObjectURL(blob);\n"
"   const img = await readImage(url);\n"

"   if(!running || token!==generation || document.hidden) return;\n"

"   raw.width = img.naturalWidth;\n"
"   raw.height = img.naturalHeight;\n"
"   rawCtx.drawImage(img,0,0);\n"
"   lastFrame = capturedAt;\n"

// 只有在展開「攝影機及系統監控」時才繪製到畫面上，節省手機效能
"   if(el('monitor').open) {\n"
"     cameraCanvas.width = raw.width;\n"
"     cameraCanvas.height = raw.height;\n"
"     cameraCtx.drawImage(raw,0,0);\n"
"   }\n"
"   el('cameraState').textContent = '攝影機連線正常';\n"

" } catch(e) {\n"
"   if(token===generation) {\n"
"     lastFrame = 0;\n"
"     frameEpoch++;\n"
"     clearAI();\n"
"     cameraCtx.clearRect(0,0,cameraCanvas.width,cameraCanvas.height);\n"
"     el('cameraState').textContent = '攝影機異常：'+e.message;\n"
"   }\n"
" } finally {\n"
"   if(url) URL.revokeObjectURL(url);\n"
// 展開監控時每 250ms 抓一張圖，收合時每 700ms 抓一張圖以省電
"   setTimeout(cameraLoop,el('monitor').open ? 250 : 700);\n"
" }\n"
"};\n"

// ==========================================
// 20. 根據物體中心點 X 座標判斷方位（畫面左/中/右三等分）
// ==========================================
"const getDirection = (x,w,width) => {\n"
" const center = x+w/2;\n"
" if(center<width/3) return '左側';\n"
" if(center>width*2/3) return '右側';\n"
" return '中央';\n"
"};\n"

// ==========================================
// 21. AI 物體辨識迴圈（每 1 秒辨識一次，信心度門檻 60%）
// ==========================================
"const aiLoop = async () => {\n"
" const token = generation;\n"
" const epoch = frameEpoch;\n"

" try {\n"
"   if(!running || !model || aiStatus!=='ready' || document.hidden) return;\n"

"   if(!lastFrame || Date.now()-lastFrame>2000) {\n"
"     clearAI();\n"
"     return;\n"
"   }\n"

"   const capturedAt = lastFrame;\n"
"   snapshot.width = raw.width;\n"
"   snapshot.height = raw.height;\n"
"   snapCtx.drawImage(raw,0,0);\n"

"   const startTime = performance.now();\n"
// 執行推論：最多偵測 10 個物體，信心度須 >= 0.60
"   const predictions = await model.detect(snapshot,10,0.60);\n"

"   if(!running || token!==generation || epoch!==frameEpoch || document.hidden) return;\n"

"   if(Date.now()-capturedAt>MAX_AI_AGE) {\n"
"     clearAI();\n"
"     return;\n"
"   }\n"

"   aiCanvas.width = snapshot.width;\n"
"   aiCanvas.height = snapshot.height;\n"
"   aiCtx.drawImage(snapshot,0,0);\n"

// 繪製綠色辨識框與中文標籤，並整理物體清單
"   const objects = predictions.map(p => {\n"
"     const [x,y,w,h] = p.bbox;\n"
"     const name = names[p.class] || p.class;\n"
"     const direction = getDirection(x,w,snapshot.width);\n"
"     const score = Math.round(p.score*100);\n"
"     const label = name+' '+score+'%';\n"

"     aiCtx.strokeStyle = '#22c55e';\n"
"     aiCtx.lineWidth = 2;\n"
"     aiCtx.strokeRect(x,y,w,h);\n"
"     aiCtx.font = '14px sans-serif';\n"

"     const tw = aiCtx.measureText(label).width;\n"
"     const tx = Math.max(0,Math.min(x,snapshot.width-tw-8));\n"
"     const ty = Math.max(0,y-20);\n"

"     aiCtx.fillStyle = '#166534';\n"
"     aiCtx.fillRect(tx,ty,tw+8,20);\n"
"     aiCtx.fillStyle = '#ffffff';\n"
"     aiCtx.fillText(label,tx+4,ty+15);\n"

"     return {name,direction,score};\n"
"   });\n"

"   detectedObjects = objects;\n"
"   lastDetection = capturedAt;\n"

"   el('objects').textContent = objects.length\n"
"     ? objects.map(o => o.direction+'：'+o.name+' '+o.score+'%').join('\\n')\n"
"     : '未辨識到已知物體';\n"

"   el('aiTime').textContent = '運算時間：'+Math.round(performance.now()-startTime)+' ms';\n"
"   el('aiState').textContent = 'AI 辨識完成';\n"

" } catch(e) {\n"
"   if(token===generation && epoch===frameEpoch) {\n"
"     clearAI();\n"
"     el('aiState').textContent = 'AI 辨識異常：'+e.message;\n"
"   }\n"
" } finally {\n"
"   setTimeout(aiLoop,AI_INTERVAL);\n"
" }\n"
"};\n"

// ==========================================
// 22. 超音波距離輪詢迴圈（每 300ms 向 ESP32 請求 /distance）
// ==========================================
"const showDistance = (d,next) => {\n"
" if(next!==level) {\n"
"   phaseStart = Date.now();\n"
"   lastVibration = 0;\n"
"   vibrate(0);\n"
" }\n"
" distance = d;\n"
" level = next;\n"
" el('distance').textContent = d>=0 ? d.toFixed(1)+' 公分' : '無有效距離資料';\n"
"};\n"

"const distanceLoop = async () => {\n"
" try {\n"
"   if(document.hidden) return;\n"

"   const requestedAt = Date.now();\n"
"   const data = await request('/distance','json');\n"
"   if(document.hidden) return;\n"

"   let d = Number(data.distance);\n"
"   let next = Number(data.level);\n"

// 檢查資料是否過期（超過 1.5 秒視為異常）
"   if(!Number.isFinite(Number(data.age_ms)) || Number(data.age_ms)+Date.now()-requestedAt>1500) {\n"
"     throw new Error('距離資料過期');\n"
"   }\n"

"   if(!Number.isFinite(d) || d<2 || d>400) {\n"
"     d = -1;\n"
"     next = -1;\n"
"   }\n"

"   if(![-1,0,1,2].includes(next)) throw new Error('資料異常');\n"

"   lastResponse = Date.now();\n"
"   showDistance(d,next);\n"
"   el('systemInfo').textContent = 'Wi-Fi：'+data.rssi+' dBm，剩餘記憶體：'+Math.round(data.heap/1024)+' KB';\n"

" } catch(e) {\n"
"   lastResponse = 0;\n"
"   showDistance(-1,-2);\n"
"   el('systemInfo').textContent = '系統連線異常';\n"
" } finally {\n"
"   setTimeout(distanceLoop,300);\n"
" }\n"
"};\n"

// ==========================================
// 23. 距離與 AI 路況資訊融合（決定要顯示與播報的文字內容）
// ==========================================
// 取得尚未過期的 AI 辨識物體清單
"const freshObjects = () => {\n"
" if(!running || aiStatus!=='ready' || !lastFrame || !lastDetection) return [];\n"
" if(Date.now()-lastDetection>MAX_AI_AGE) return [];\n"
" if(Date.now()-lastFrame>2000) return [];\n"
" return detectedObjects;\n"
"};\n"

// 將辨識到的物體整理成自然語句（優先報前方，同方向重複物體去重，並限制播報數量）
"const describeObjects = (objects,limit) => {\n"
" if(!el('describe').checked || !objects.length) return '';\n"
" const parts = [];\n"
" for(const dir of ['中央','左側','右側']) {\n"
"   const group = objects.filter(o => o.direction===dir).map(o => o.name);\n"
"   const labels = [...new Set(group)].slice(0,limit).sort();\n"
"   if(!labels.length) continue;\n"
"   const position = dir==='中央' ? '前方' : dir;\n"
"   parts.push(position+'有'+labels.join('和'));\n"
"   limit -= labels.length;\n"
"   if(!limit) break;\n"
" }\n"
" return parts.join('，');\n"
"};\n"

// 綜合系統狀態、距離危險等級與 AI 物體，產生最終播報文字與重複間隔 (repeat)
"const buildRoad = () => {\n"
" if(!running) {\n"
"   return {key:'stopped',text:'智慧輔助尚未啟動',repeat:0};\n"
" }\n"
" if(level===-2) {\n"
"   return {key:'offline',text:'系統連線中斷，請停止前進並確認路況',repeat:8000};\n"
" }\n"
" if(level===-1) {\n"
"   return {key:'sensorError',text:'距離感測異常，請停止前進並確認路況',repeat:8000};\n"
" }\n"

// 危險時最多報 1 個物體、注意時 2 個、安全時 3 個，避免語音過長延誤反應
" const description = describeObjects(freshObjects(),level===2 ? 1 : level===1 ? 2 : 3);\n"
" const objectKey = 'objects:'+description;\n"
" if(level===2 || level===1) {\n"
"   const danger = level===2;\n"
"   const key = description ? objectKey : (danger ? 'danger' : 'warning');\n"
"   const prefix = description ? description+'。' : '';\n"
"   const alert = danger ? '危險，請停止前進。' : '注意，';\n"
"   const text = prefix+alert+'前方測距約'+Math.round(distance)+'公分。';\n"
"   return {key,text,repeat:danger ? 4000 : 6000};\n"
" }\n"

" if(aiStatus==='loading') {\n"
"   return {key:'loading',text:'AI 正在載入，目前僅使用距離感測',repeat:0};\n"
" }\n"
" if(aiStatus==='failed') {\n"
"   return {key:'aiFailed',text:'AI 無法啟動，目前僅使用距離感測',repeat:15000};\n"
" }\n"
" if(!lastFrame || Date.now()-lastFrame>2000) {\n"
"   return {key:'cameraError',text:'攝影機影像異常，目前僅使用距離感測',repeat:10000};\n"
" }\n"
" if(!lastDetection || Date.now()-lastDetection>MAX_AI_AGE) {\n"
"   return {key:'aiUnavailable',text:'目前沒有有效的 AI 辨識資料',repeat:15000};\n"
" }\n"
" if(description) {\n"
"   return {key:objectKey,text:description,repeat:15000};\n"
" }\n"

" return {key:'ready',text:'AI 已就緒，目前未達近距離警報門檻，不代表道路安全',repeat:0};\n"
"};\n"

// ==========================================
// 24. 自動語音播報排程（處理優先插播與防洗版冷卻時間）
// ==========================================
"const updateVoice = () => {\n"
" const road = buildRoad();\n"

" if(el('roadMessage').textContent!==road.text) {\n"
"   el('roadMessage').textContent = road.text;\n"
" }\n"

" if(!running || !el('voice').checked || document.hidden) return;\n"

" const changed = level!==lastVoiceLevel;\n"
" const urgent = level===2 || level<0;\n"
" const named = road.key.startsWith('objects:');\n"
" const firstName = named && !lastVoiceKey.startsWith('objects:');\n"
" const priority = (changed && level!==0) || firstName;\n"

" if(changed) {\n"
"   lastVoiceLevel = level;\n"
"   lastVoiceKey = '';\n"
"   cancelSpeech();\n"
" }\n"

" const now = Date.now();\n"
" if(!priority && activeSpeech) return;\n"
" if(!priority && now-lastVoiceTime<2000) return;\n"

" if(road.key===lastVoiceKey || (!changed && level>0 && !named)) {\n"
"   if(road.repeat===0) return;\n"
"   if(now-lastVoiceTime<road.repeat) return;\n"
" }\n"

" speak(road.text,urgent);\n"
" lastVoiceKey = road.key;\n"
" lastVoiceTime = now;\n"
"};\n"

// ==========================================
// 25. 手動「朗讀目前路況」按鈕事件
// ==========================================
"el('readRoad').onclick = () => {\n"
" if(Date.now()-lastResponse>1500) showDistance(-1,-2);\n"
" const road = buildRoad();\n"
" speak(road.text,running && (level===2 || level<0));\n"
" lastVoiceTime = Date.now();\n"
" lastVoiceKey = road.key;\n"
" lastVoiceLevel = level;\n"
"};\n"

// ==========================================
// 26. 語音測試與設定切換事件
// ==========================================
"el('testVoice').onclick = () => {\n"
" if(running && level!==0) {\n"
"   speak(buildRoad().text,true);\n"
" } else {\n"
"   speak('您好，這是智慧行走輔助系統的語音測試');\n"
" }\n"
"};\n"

"el('voiceMode').onchange = () => {\n"
" cancelSpeech();\n"
" lastVoiceKey = '';\n"
" if(running && level!==0) speak(buildRoad().text,true);\n"
" else speak('播報模式已切換');\n"
"};\n"

"el('voice').onchange = () => {\n"
" cancelSpeech();\n"
" lastVoiceKey = '';\n"
" lastVoiceLevel = -99;\n"
"};\n"

// ==========================================
// 27. 聲音與震動警報控制（依危險等級調整頻率與節奏）
// ==========================================
"const updateAlarm = () => {\n"
" if(!running || document.hidden) return;\n"

" const now = Date.now();\n"
" const elapsed = now-phaseStart;\n"

" let audible = false;\n"
" let frequency = 1000;\n"

// 危險(2)：1600Hz 連續長音；注意(1)：1000Hz 間歇逼逼聲；異常(<0)：600Hz 雙短音
" if(level===2) {\n"
"   audible = true;\n"
"   frequency = 1600;\n"
" } else if(level===1) {\n"
"   audible = elapsed%500<200;\n"
"   frequency = 1000;\n"
" } else if(level<0) {\n"
"   const p = elapsed%2000;\n"
"   audible = p<100 || (p>=250 && p<350);\n"
"   frequency = 600;\n"
" }\n"

// 語音播報中自動降低警報音量 (乘以 0.2)，避免蓋過人聲
" if(gain && audio) {\n"
"   oscillator.frequency.value = frequency;\n"
"   let volume = el('sound').checked && audible ? 0.12 : 0;\n"
"   if(activeSpeech || el('voiceMode').value==='reader') volume *= 0.2;\n"
"   gain.gain.setTargetAtTime(volume,audio.currentTime,0.01);\n"
" }\n"

// 手機震動節奏控制（每 700ms 觸發一次）
" if(!el('vibration').checked || level===0) {\n"
"   vibrate(0);\n"
" } else if(now-lastVibration>=700) {\n"
"   lastVibration = now;\n"
"   if(level===2) vibrate([200,50,200]);\n"
"   else if(level===1) vibrate(150);\n"
"   else vibrate([80,100,80]);\n"
" }\n"
"};\n"

// ==========================================
// 28. 瀏覽器相容性提示與網頁背景切換處理
// ==========================================
"el('support').textContent =\n"
" (hasSpeech ? '支援系統語音' : '不支援系統語音，請使用螢幕閱讀器')+'。'+\n"
" (hasVibration ? '震動功能需實機測試。' : '此瀏覽器不支援網頁震動。');\n"

// 當手機鎖定或切換至其他 App 時，自動安全停止所有警報與輔助功能
"document.addEventListener('visibilitychange',() => {\n"
" if(document.hidden) {\n"
"   stopOutput();\n"
"   running = false;\n"
"   generation++;\n"
"   frameEpoch++;\n"
"   lastFrame = 0;\n"
"   lastResponse = 0;\n"
"   clearAI();\n"
"   el('systemState').textContent = '系統已暫停，請重新啟動';\n"
"   el('roadMessage').textContent = '網頁離開前景，智慧輔助已停止';\n"
" } else {\n"
"   showDistance(-1,-2);\n"
"   lastVoiceLevel = -99;\n"
" }\n"
"});\n"

// ==========================================
// 29. 啟動前端各個背景迴圈與 100ms 主狀態更新計時器
// ==========================================
"cameraLoop();\n"
"distanceLoop();\n"
"aiLoop();\n"

"setInterval(() => {\n"
" if(document.hidden) return;\n"

// 若超過 1.5 秒未收到 ESP32 回應，判定為斷線 (-2)
" if(Date.now()-lastResponse>1500) {\n"
"   showDistance(-1,-2);\n"
" }\n"

// 更新頂部狀態列的文字與背景顏色（紅=危險/異常、黃=注意、綠=正常）
" if(running) {\n"
"   const bad = level<0 || level===2;\n"
"   const state = el('systemState');\n"

"   if(level===2) {\n"
"     state.textContent = '危險：請停止前進';\n"
"   } else if(level<0) {\n"
"     state.textContent = '距離感測或連線異常';\n"
"   } else if(level===1) {\n"
"     state.textContent = '注意：前方距離過近';\n"
"   } else if(aiStatus==='ready') {\n"
"     state.textContent = '智慧輔助運作中';\n"
"   } else if(aiStatus==='failed') {\n"
"     state.textContent = 'AI 異常，僅距離感測運作';\n"
"   } else {\n"
"     state.textContent = 'AI 正在載入';\n"
"   }\n"

"   state.style.background = bad ? '#b91c1c' : level===1 ? '#854d0e' : '#166534';\n"
"   state.style.color = '#ffffff';\n"
" } else {\n"
"   el('systemState').style.background = '#e2e8f0';\n"
"   el('systemState').style.color = '#142438';\n"
" }\n"

" updateAlarm();\n"
" updateVoice();\n"
"},100);\n";

// ==========================================
// 30. HTTP 路由處理：網頁首頁 (/)
// ==========================================
void handleRoot() {
  server.sendHeader("Cache-Control", "no-store"); // 禁止瀏覽器快取
  server.send_P(200, "text/html; charset=utf-8", webpage);
}

// ==========================================
// 31. HTTP 路由處理：JavaScript 檔案 (/script.js)
// ==========================================
void handleScript() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "application/javascript; charset=utf-8", javascript);
}

// ==========================================
// 32. HTTP 路由處理：回傳 JSON 格式的距離與系統資訊 (/distance)
// ==========================================
void handleDistance() {
  String json = "{\"distance\":";
  json += String(currentDistance, 1);

  json += ",\"level\":";
  json += String(warningLevel);

  json += ",\"age_ms\":";
  json += String(millis() - lastSample); // 告知前端這筆資料是幾毫秒前測得的

  json += ",\"rssi\":";
  json += String(WiFi.RSSI());           // Wi-Fi 訊號強度 (dBm)

  json += ",\"heap\":";
  json += String(ESP.getFreeHeap());     // ESP32 剩餘可用記憶體 (Bytes)

  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// ==========================================
// 33. HTTP 路由處理：擷取並回傳單張 JPEG 照片 (/capture)
// ==========================================
void handleCapture() {
  if (!cameraReady) {
    server.send(503, "text/plain", "Camera unavailable");
    return;
  }

  // 從攝影機取得一張影像緩衝區
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    server.send(500, "text/plain", "Camera capture failed");
    return;
  }

  if (fb->format != PIXFORMAT_JPEG) {
    esp_camera_fb_return(fb);            // 發生錯誤時務必歸還緩衝區，避免記憶體洩漏
    server.send(500, "text/plain", "Invalid JPEG");
    return;
  }

  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);

  // 傳送完畢後歸還影像緩衝區
  esp_camera_fb_return(fb);
}

// ==========================================
// 34. HTTP 路由處理：檢查系統版本與硬體狀態 (/version)
// ==========================================
void handleVersion() {
  String result = "Firmware: ";
  result += VERSION;
  result += "\nIP: ";
  result += WiFi.localIP().toString();
  result += "\nCamera: ";
  result += (cameraReady ? "OK" : "FAILED");
  result += "\nPSRAM: ";
  result += (psramFound() ? "OK" : "FAILED");
  result += "\nAvailable routes:\n/\n/capture\n/distance\n/script.js\n/version";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain; charset=utf-8", result);
}

// ==========================================
// 35. Wi-Fi 連線狀態監控與自動重連
// ==========================================
void updateWiFi() {
  bool connected = WiFi.status() == WL_CONNECTED;

  if (connected) {
    // 首次連上 Wi-Fi 時啟動網頁伺服器
    if (!serverStarted) {
      server.begin();
      serverStarted = true;
    }

    // 剛連上線時，在序列埠印出 IP 位址方便除錯
    if (!wasConnected) {
      String ip = WiFi.localIP().toString();
      Serial.println("====================");
      Serial.println(VERSION);
      Serial.println("Wi-Fi 連線成功");
      Serial.print("主網站：http://");
      Serial.println(ip);
      Serial.print("版本：http://");
      Serial.print(ip);
      Serial.println("/version");
      Serial.println("====================");
    }
  } else {
    if (wasConnected) {
      Serial.println("Wi-Fi 連線中斷");
    }

    // 斷線時每 10 秒嘗試重新連線一次
    if (millis() - lastReconnect >= 10000) {
      lastReconnect = millis();
      WiFi.reconnect();
      Serial.println("正在重新連線");
    }
  }

  wasConnected = connected;
}

// ==========================================
// 36. 系統初始化 (開機時執行一次)
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(VERSION);

  // 初始化超音波腳位
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // 初始化攝影機
  cameraReady = initCamera();

  // 註冊網頁伺服器路由
  server.on("/", HTTP_GET, handleRoot);
  server.on("/capture", HTTP_GET, handleCapture);
  server.on("/distance", HTTP_GET, handleDistance);
  server.on("/script.js", HTTP_GET, handleScript);
  server.on("/version", HTTP_GET, handleVersion);

  // 處理不存在的路徑 (404)
  server.onNotFound([]() {
    server.send(404, "text/plain", "404 Not Found - ESP32-AI-V3.3");
  });

  // 設定 Wi-Fi 為 STA (用戶端) 模式並關閉休眠以降低延遲
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);

  lastReconnect = millis();
  Serial.println("正在連接 Wi-Fi");
}

// ==========================================
// 37. 主迴圈 (開機後持續重複執行)
// ==========================================
void loop() {
  updateSensor();                        // 定時更新超音波測距
  updateWiFi();                          // 維持 Wi-Fi 連線與伺服器運作

  // 若已連線，處理來自瀏覽器的 HTTP 請求
  if (serverStarted && WiFi.status() == WL_CONNECTED) {
    server.handleClient();
  }

  // 每 5 秒在序列埠印出一次目前距離、危險等級與剩餘記憶體
  if (millis() - lastPrint >= 5000) {
    lastPrint = millis();
    Serial.print("Distance: ");
    Serial.print(currentDistance);
    Serial.print(" cm | Level: ");
    Serial.print(warningLevel);
    Serial.print(" | Heap: ");
    Serial.println(ESP.getFreeHeap());
  }

  delay(2);                              // 短暫讓出 CPU 資源給背景系統任務
}