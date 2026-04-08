#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <HTTPClient.h>
#include "esp_http_server.h"
#include "protocol.h" // Ensure this file exists, or remove process_uart related logic below
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include <time.h>
#include "mbedtls/md.h"
#include "mbedtls/base64.h"

/* ================= User Configuration Area ================= */
//const char* ssid = "CMCC-C6EA";
//const char* password = "335473HB";
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

// BEMFA MQTT Configuration
const char* mqtt_server = "YOUR_MQTT_SERVER";
const int mqtt_port = 9501;
const char* mqtt_uid = "YOUR_MQTT_UID";
const char* mqtt_topic = "YOUR_MQTT_TOPIC";

// 阿里云 OSS 配置 (替换了原有的 GitHub 配置)
const char* oss_endpoint = "oss-cn-shanghai.aliyuncs.com";
const char* oss_bucket = "car-sentry-img"; // <--- 请修改为你创建的 Bucket 名称
const char* oss_access_id = "YOUR_OSS_ACCESS_KEY_ID";
const char* oss_access_secret = "YOUR_OSS_ACCESS_KEY_SECRET";

// 邮件配置 (Disabled)
// Email functionality has been removed

/* ================= Hardware Configuration ================= */
#define UART_RX_PIN 41
#define UART_TX_PIN 42
#define UART_BAUD 921600
#define LED_PIN 2

// ESP32-S3 CAM Pin Definitions
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13
#define SD_MMC_CLK 39
#define SD_MMC_CMD 38
#define SD_MMC_D0 40

/* ================= Global Objects ================= */
WiFiClient espClient;
PubSubClient client(espClient);
httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;

// 前向声明
void process_uart();
void sendControlCommand(uint8_t wifi_status, uint8_t sd_status, uint8_t cmd_id);
void handleOTARequest();

// Sensor Data
Payload_Sensor_t latest_sensor = {0};
uint32_t latest_rx_time = 0;

// Global Variables
String global_img_url = "null";
String ota_debug_info = "等待中...";

// 调试信息缓冲区 (环形缓冲区，最大保留50KB)
String debug_info = "";
const int MAX_DEBUG_SIZE = 50 * 1024;

void addDebugInfo(const String& info) {
  unsigned long ts = millis();
  String timestamp = String(ts / 1000) + "." + String(ts % 1000);
  String msg = "[" + timestamp + "] " + info + "\n";
  
  debug_info += msg;
  
  if (debug_info.length() > MAX_DEBUG_SIZE) {
    debug_info = debug_info.substring(debug_info.length() - (MAX_DEBUG_SIZE / 2));
  }
}

// 拍照任务参数结构体 (重构：改为传递复制后的缓冲指针，解决卡顿)
typedef struct {
  uint8_t *img_buf;
  size_t img_len;
  bool is_vibration;
} PhotoTaskParams;

// UART Protocol Related
enum RxState { WAIT_HEAD, WAIT_BODY };
RxState state = WAIT_HEAD;
uint8_t rx_buf[UART_PACKET_LEN];
uint8_t rx_idx = 0;
uint32_t last_byte_time = 0;

bool cameraInitialized = false;
bool sdCardMounted = false;
bool isUploading = false;

// Recording Related
volatile bool isRecording = false;
unsigned long recordEndTime = 0;
File videoFile;
int recordDuration = 30000; 
char recFileName[64] = {0}; 

// File Transfer Status
bool isFileTransferring = false;

// YMODEM Transfer Context
YMODEM_Context_t ymodem_context = {
    .state = YMODEM_STATE_IDLE,
    .current_packet = 0,
    .file_size = 0,
    .bytes_sent = 0,
    .last_activity_time = 0,
    .use_1024_packets = true  // 默认使用1024字节数据包以提高效率
};

// ACK Packet Receive Status
bool ack_received = false;
uint32_t last_ack_packet_index = 0;

TaskHandle_t uploadTaskHandle = NULL;


// =================== 前端界面 (HTML/CSS/JS) ===================
const char* INDEX_HTML = "<!DOCTYPE html>\n"
"<html lang=\"zh-CN\">\n"
"<head>\n"
"    <meta charset=\"UTF-8\">\n"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0, user-scalable=no\">\n"
"    <title>ESP32-S3 DVR Pro</title>\n"
"    <style>\n"
"        :root { \n"
"            --primary: #007bff; \n"
"            --danger: #dc3545; \n"
"            --success: #28a745; \n"
"            --warning: #ffc107;\n"
"            --dark: #121212; \n"
"            --card: #1e1e1e; \n"
"            --text: #e0e0e0; \n"
"            --overlay: rgba(0,0,0,0.7);\n"
"        }\n"
"        body { font-family: sans-serif; background: var(--dark); color: var(--text); margin: 0; padding: 10px; text-align: center; }\n"
"        .container { max-width: 800px; margin: 0 auto; }\n"
"        \n"
"        /* 视频流区域 */\n"
"        .stream-box { \n"
"            position: relative; \n"
"            background: #000; \n"
"            border-radius: 8px; \n"
"            overflow: hidden; \n"
"            min-height: 240px; \n"
"            display: flex; \n"
"            justify-content: center; \n"
"            align-items: center;\n"
"        }\n"
"        #stream-view { width: 100%; height: auto; display: block; }\n"
"        \n"
"        /* 悬浮信息 */\n"
"        .paused-overlay {\n"
"            position: absolute; top: 50%; left: 50%; transform: translate(-50%, -50%);\n"
"            font-size: 24px; font-weight: bold; color: white;\n"
"            background: var(--overlay); padding: 10px 20px; border-radius: 8px;\n"
"            display: none; pointer-events: none;\n"
"        }\n"
"        .rec-badge {\n"
"            position: absolute; top: 10px; right: 10px;\n"
"            background: var(--danger); color: white;\n"
"            padding: 4px 8px; border-radius: 4px; font-size: 12px; font-weight: bold;\n"
"            display: none; animation: blink 1s infinite;\n"
"        }\n"
"\n"
"        /* 面板样式 */\n"
"        .panel { background: var(--card); border-radius: 8px; padding: 15px; margin-top: 15px; text-align: left; }\n"
"        .panel h4 { margin: 0 0 15px 0; border-bottom: 1px solid #333; padding-bottom: 10px; color: var(--primary); }\n"
"        \n"
"        .controls-row { display: flex; gap: 10px; margin-bottom: 15px; align-items: center; flex-wrap: wrap; }\n"
"        label { color: #aaa; font-size: 14px; min-width: 40px;}\n"
"        select { background: #333; color: white; border: 1px solid #444; padding: 8px; border-radius: 4px; flex: 1; outline: none; }\n"
"        \n"
"        button { border: none; padding: 10px 15px; border-radius: 5px; color: white; cursor: pointer; font-weight: bold; transition: 0.2s; }\n"
"        button:active { transform: scale(0.98); }\n"
"        .btn-play { background: var(--primary); width: 100px; }\n"
"        .btn-stop { background: var(--warning); color: #000; width: 100px; }\n"
"        .btn-rec { background: var(--danger); width: 100%; }\n"
"        .btn-refresh { background: var(--success); padding: 5px 10px; font-size: 12px; }\n"
"\n"
"        /* 文件列表 */\n"
"        .file-list { max-height: 250px; overflow-y: auto; }\n"
"        .file-item { display: flex; justify-content: space-between; align-items: center; padding: 10px; border-bottom: 1px solid #333; background: #252525; margin-bottom: 5px; border-radius: 4px; }\n"
"        .file-name { font-size: 13px; word-break: break-all; }\n"
"        .file-meta { font-size: 11px; color: #888; display: block; margin-top: 2px;}\n"
"        .btn-dl { background: var(--primary); padding: 5px 10px; font-size: 12px; text-decoration: none; border-radius: 3px; color: white; margin-right: 5px;}\n"
"        .btn-ren { background: #ffc107; padding: 5px 10px; font-size: 12px; margin-right: 5px; }\n"
"        .btn-del { background: #555; padding: 5px 10px; font-size: 12px; }\n"
"        \n"
"        /* 全屏按钮 */\n"
"        .fullscreen-btn {\n"
"            position: absolute;\n"
"            bottom: 10px;\n"
"            right: 10px;\n"
"            background: rgba(0,0,0,0.5);\n"
"            color: white;\n"
"            border: none;\n"
"            padding: 8px 12px;\n"
"            border-radius: 4px;\n"
"            cursor: pointer;\n"
"            font-size: 14px;\n"
"            z-index: 100;\n"
"        }\n"
"        .fullscreen-btn:hover { background: rgba(0,0,0,0.7); }\n"
"        \n"
"        /* 全屏模式 - 强制横屏 */\n"
"        .stream-fullscreen {\n"
"            position: fixed !important;\n"
"            top: 0 !important;\n"
"            left: 0 !important;\n"
"            width: 100vw !important;\n"
"            height: 100vh !important;\n"
"            z-index: 9999 !important;\n"
"            border-radius: 0 !important;\n"
"            background: #000 !important;\n"
"        }\n"
"        .stream-fullscreen #stream-view {\n"
"            width: 100vh !important;\n"
"            height: 100vw !important;\n"
"            object-fit: cover !important;\n"
"            transform: rotate(90deg);\n"
"        }\n"
"\n"
"        @keyframes blink { 50% { opacity: 0.5; } }\n"
"    </style>\n"
"</head>\n"
"<body>\n"
"    <div class=\"container\">\n"
"        <div class=\"stream-box\" id=\"streamBox\">\n"
"            <img id=\"stream-view\" src=\"\" onerror=\"onStreamError()\">\n"
"            <div id=\"paused-text\" class=\"paused-overlay\">PAUSED</div>\n"
"            <div id=\"rec-badge\" class=\"rec-badge\">REC</div>\n"
"            <button id=\"fullscreen-btn\" class=\"fullscreen-btn\" onclick=\"toggleFullscreen()\">⛶ 全屏</button>\n"
"        </div>\n"
"\n"
"        <div class=\"panel\">\n"
"            <h4>📡 实时控制</h4>\n"
"            <div class=\"controls-row\">\n"
"                <button id=\"toggle-btn\" class=\"btn-stop\" onclick=\"toggleStream()\">⏸ 暂停</button>\n"
"                \n"
"                <label>画质:</label>\n"
"                <select id=\"quality\" onchange=\"changeQuality(this.value)\">\n"
"                    <option value=\"10\">极高 (10)</option>\n"
"                    <option value=\"12\" selected>高 (12)</option>\n"
"                    <option value=\"20\">标准 (20)</option>\n"
"                    <option value=\"40\">一般 (40)</option>\n"
"                    <option value=\"60\">低 (60)</option>\n"
"                </select>\n"
"            </div>\n"
"            <div style=\"margin-top:10px;\">\n"
"                <a href=\"/gallery\" target=\"_blank\" style=\"display:inline-block; padding:10px 20px; background:#e83e8c; color:white; text-decoration:none; border-radius:5px; font-size:14px; margin-right:10px;\">🖼️ 相册</a>\n"
"                <a href=\"/serial_debug\" target=\"_blank\" style=\"display:inline-block; padding:10px 20px; background:#6f42c1; color:white; text-decoration:none; border-radius:5px; font-size:14px; margin-right:10px;\">🔌 串口调试</a>\n"
"                <a href=\"/debug_page\" target=\"_blank\" style=\"display:inline-block; padding:10px 20px; background:#1f6feb; color:white; text-decoration:none; border-radius:5px; font-size:14px;\">🔧 系统调试</a>\n"
"            </div>\n"
"        </div>\n"
"\n"
"        <div class=\"panel\">\n"
"            <h4>📹 录像设置</h4>\n"
"            <div class=\"controls-row\">\n"
"                <label>时长:</label>\n"
"                <select id=\"duration\">\n"
"                    <option value=\"10000\">10 秒</option>\n"
"                    <option value=\"30000\" selected>30 秒</option>\n"
"                    <option value=\"60000\">1 分钟</option>\n"
"                    <option value=\"300000\">5 分钟</option>\n"
"                </select>\n"
"            </div>\n"
"            <div style=\"display:flex; gap:10px;\">\n"
"                <button id=\"btn-capture\" class=\"btn-play\" onclick=\"capturePhoto()\" style=\"flex:1;\">📷 拍照</button>\n"
"                <button id=\"btn-record\" class=\"btn-rec\" onclick=\"startRecording()\" style=\"flex:1;\">🔴 录像</button>\n"
"            </div>\n"
"        </div>\n"
"\n"
"        <div class=\"panel\">\n"
"            <div style=\"display:flex; justify-content:space-between; align-items:center; margin-bottom:10px;\">\n"
"                <h4 style=\"margin:0; border:none;\">📂 SD卡文件</h4>\n"
"                <div>\n"
"                    <button id=\"view-toggle-btn\" class=\"btn-refresh\" onclick=\"toggleView()\" title=\"切换视图\">▦</button>\n"
"                    <button class=\"btn-refresh\" onclick=\"loadFiles()\" style=\"margin-left:5px;\">↻</button>\n"
"                </div>\n"
"            </div>\n"
"            \n"
"            <!-- 文件上传区域 -->\n"
"            <div style=\"margin-bottom:15px; padding:10px; background:#252525; border-radius:4px;\">\n"
"                <h5 style=\"margin:0 0 10px 0; font-size:14px; color:#aaa;\">⬆️ 上传文件</h5>\n"
"                <form id=\"upload-form\" enctype=\"multipart/form-data\" onsubmit=\"uploadFile(event)\">\n"
"                    <input type=\"file\" id=\"file-input\" name=\"file\" style=\"margin-bottom:10px; color:white;\">\n"
"                    <button type=\"submit\" class=\"btn-play\" style=\"width:100%;\">开始上传</button>\n"
"                </form>\n"
"                <div id=\"upload-status\" style=\"margin-top:10px; font-size:12px; color:#888;\"></div>\n"
"            </div>\n"
"            \n"
"            <!-- OTA调试信息区域 -->\n"
"            <div id=\"ota-debug\" style=\"margin-bottom:15px; padding:10px; background:#1a1a2e; border-radius:4px; border:1px solid #333; text-align:left; font-family:monospace; font-size:11px; color:#0f0; max-height:150px; overflow-y:auto;\">\n"
"                OTA状态: 等待中...\n"
"            </div>\n"
"            \n"
"            <div id=\"file-list\" class=\"file-list\"></div>\n"
"            <div style=\"margin-top:10px; font-size:12px; color:#888;\">\n"
"                状态: <span id=\"sys-status\">--</span> | 空间: <span id=\"sd-info\">--</span>\n"
"            </div>\n"
"        </div>\n"
"    </div>\n"
"\n"
"    <script>\n"
"        const streamImg = document.getElementById('stream-view');\n"
"        const toggleBtn = document.getElementById('toggle-btn');\n"
"        const pausedText = document.getElementById('paused-text');\n"
"        const recBadge = document.getElementById('rec-badge');\n"
"        const btnRec = document.getElementById('btn-record');\n"
"\n"
"        // 状态变量\n"
"        let isPlaying = false;\n"
"        let isRecording = false;\n"
"        // 自动获取当前访问的IP，适配 Station 模式\n"
"        let streamHost = window.location.hostname; \n"
"        \n"
"        window.onload = () => {\n"
"            startStream();\n"
"            setInterval(checkStatus, 2000);\n"
"            loadFiles();\n"
"        };\n"
"\n"
"        function startStream() {\n"
"            streamImg.src = `http://${streamHost}:81/stream?t=${Date.now()}`;\n"
"            isPlaying = true;\n"
"            updateUI(true);\n"
"        }\n"
"\n"
"        function stopStream() {\n"
"            window.stop(); \n"
"            streamImg.src = \"\";\n"
"            isPlaying = false;\n"
"            updateUI(false);\n"
"        }\n"
"\n"
"        function toggleStream() {\n"
"            if (isPlaying) stopStream();\n"
"            else startStream();\n"
"        }\n"
"\n"
"        function toggleFullscreen() {\n"
"            const box = document.getElementById('streamBox');\n"
"            const btn = document.getElementById('fullscreen-btn');\n"
"            const streamImg = document.getElementById('stream-view');\n"
"            \n"
"            if (box.classList.contains('stream-fullscreen')) {\n"
"                // 退出全屏\n"
"                box.classList.remove('stream-fullscreen');\n"
"                streamImg.style.transform = '';\n"
"                btn.innerText = '⛶ 全屏';\n"
"                btn.style.position = 'absolute';\n"
"                btn.style.bottom = '10px';\n"
"                btn.style.right = '10px';\n"
"            } else {\n"
"                // 进入全屏\n"
"                box.classList.add('stream-fullscreen');\n"
"                streamImg.style.transform = 'rotate(90deg)';\n"
"                btn.innerText = '✕ 退出';\n"
"                btn.style.position = 'fixed';\n"
"                btn.style.bottom = '20px';\n"
"                btn.style.right = '20px';\n"
"            }\n"
"        }\n"
"\n"
"        function updateUI(playing) {\n"
"            if (playing) {\n"
"                toggleBtn.innerText = \"⏸ 暂停\";\n"
"                toggleBtn.className = \"btn-stop\";\n"
"                pausedText.style.display = \"none\";\n"
"            } else {\n"
"                toggleBtn.innerText = \"▶ 播放\";\n"
"                toggleBtn.className = \"btn-play\";\n"
"                pausedText.style.display = \"block\";\n"
"            }\n"
"        }\n"
"\n"
"        function onStreamError() {\n"
"            if(isPlaying) {\n"
"                console.log(\"Stream lost, retrying...\");\n"
"                setTimeout(startStream, 1000);\n"
"            }\n"
"        }\n"
"\n"
"        function changeQuality(val) {\n"
"            fetch(`/control?var=quality&val=${val}`);\n"
"        }\n"
"\n"
"        // --- 录像控制逻辑 (含停止功能) ---\n"
"\n"
"        function capturePhoto() {\n"
"            if (isRecording) {\n"
"                alert('录像中，请先停止录像');\n"
"                return;\n"
"            }\n"
"            \n"
"            // 生成文件名\n"
"            const now = new Date();\n"
"            const pad = (n) => n.toString().padStart(2, '0');\n"
"            const timeStr = now.getFullYear() + \n"
"                pad(now.getMonth() + 1) + \n"
"                pad(now.getDate()) + '_' + \n"
"                pad(now.getHours()) + \n"
"                pad(now.getMinutes()) + \n"
"                pad(now.getSeconds());\n"
"            \n"
"            const filename = 'IMG_' + timeStr + '.jpg';\n"
"            const url = '/capture?filename=' + encodeURIComponent(filename);\n"
"            \n"
"            fetch(url).then(r => r.text()).then(msg => {\n"
"                if (msg.includes('OK') || msg.includes('Success')) {\n"
"                    alert('拍照成功: ' + filename);\n"
"                    setTimeout(loadFiles, 500);\n"
"                } else {\n"
"                    alert('拍照失败: ' + msg);\n"
"                }\n"
"            }).catch(err => {\n"
"                alert('拍照失败: 网络错误');\n"
"            });\n"
"        }\n"
"\n"
"        function startRecording() {\n"
"            if (isRecording) return;\n"
"            const ms = document.getElementById('duration').value;\n"
"            \n"
"            // 时间戳文件名生成\n"
"            const now = new Date();\n"
"            const pad = (n) => n.toString().padStart(2, '0');\n"
"            const timeStr = now.getFullYear() + \n"
"                            pad(now.getMonth() + 1) + \n"
"                            pad(now.getDate()) + \"_\" + \n"
"                            pad(now.getHours()) + \n"
"                            pad(now.getMinutes()) + \n"
"                            pad(now.getSeconds());\n"
"            const fileName = `DVR_${timeStr}`;\n"
"            \n"
"            btnRec.innerText = \"请求中...\";\n"
"            btnRec.disabled = true; // 防止重复点击\n"
"            \n"
"            fetch(`/action?go=record&duration=${ms}&name=${fileName}`)\n"
"                .then(() => {\n"
"                    setTimeout(checkStatus, 500);\n"
"                }); \n"
"        }\n"
"\n"
"        // 停止录像函数\n"
"        function stopRecording() {\n"
"            if (!confirm(\"确定停止录像并保存吗？\")) return;\n"
"            \n"
"            btnRec.innerText = \"停止中...\";\n"
"            fetch(`/action?go=stop`)\n"
"                .then(() => {\n"
"                    setTimeout(checkStatus, 500);\n"
"                    setTimeout(loadFiles, 1500); \n"
"                });\n"
"        }\n"
"\n"
"        // 系统状态轮询 & 按钮状态切换\n"
"        function checkStatus() {\n"
"            fetch('/status')\n"
"                .then(r => r.json())\n"
"                .then(data => {\n"
"                    isRecording = data.recording;\n"
"                    \n"
"                    if(isRecording) {\n"
"                        recBadge.style.display = 'block';\n"
"                        btnRec.innerText = \"⬛ 停止录像\";\n"
"                        btnRec.style.background = \"#ffc107\"; // 黄色警告色\n"
"                        btnRec.style.color = \"#000\";\n"
"                        btnRec.disabled = false;\n"
"                        btnRec.onclick = stopRecording;\n"
"                    } else {\n"
"                        recBadge.style.display = 'none';\n"
"                        btnRec.innerText = \"🔴 开始录像\";\n"
"                        btnRec.style.background = \"#dc3545\"; // 红色\n"
"                        btnRec.style.color = \"#fff\";\n"
"                        btnRec.disabled = false;\n"
"                        btnRec.onclick = startRecording;\n"
"                    }\n"
"\n"
"                    document.getElementById('sys-status').innerText = isRecording ? \"Recording\" : \"Idle\";\n"
"                    document.getElementById('sd-info').innerText = `${data.free}MB / ${data.total}MB`;\n"
"                });\n"
"        }\n"
"\n"
"        // 视图模式切换\n"
"        let listViewMode = 'list';\n"
"        function toggleView() {\n"
"            listViewMode = listViewMode === 'list' ? 'grid' : 'list';\n"
"            document.getElementById('view-toggle-btn').innerText = listViewMode === 'list' ? '▦' : '☰';\n"
"            loadFiles();\n"
"        }\n"
"\n"
"        function loadFiles() {\n"
"            const list = document.getElementById('file-list');\n"
"            list.innerHTML = '<div style=\"text-align:center; color:#666; padding:10px;\">加载中...</div>';\n"
"            \n"
"            fetch('/list').then(r => r.json()).then(files => {\n"
"                list.innerHTML = \"\";\n"
"                if(files.length === 0) {\n"
"                    list.innerHTML = '<div style=\"text-align:center; color:#666; padding:10px;\">暂无文件</div>';\n"
"                    return;\n"
"                }\n"
"                files.sort((a, b) => b.name.localeCompare(a.name));\n"
"                \n"
"                files.forEach(f => {\n"
"                    let size = (f.size/1024).toFixed(1) + \"KB\";\n"
"                    if(f.size > 1024*1024) size = (f.size/1024/1024).toFixed(1) + \"MB\";\n"
"                    \n"
"                    const div = document.createElement('div');\n"
"                    div.className = 'file-item';\n"
"                    div.innerHTML = `\n"
"                        <div>\n"
"                            <div class=\"file-name\">${f.name}</div>\n"
"                            <span class=\"file-meta\">${size}</span>\n"
"                        </div>\n"
"                        <div>\n"
"                            <a href=\"/file?path=${f.name}\" download=\"${f.name}\" class=\"btn-dl\">⬇</a>\n"
"                            <button class=\"btn-ren\" onclick=\"renFile('${f.name}')\">✏</button>\n"
"                            <button class=\"btn-del\" onclick=\"delFile('${f.name}')\">🗑</button>\n"
"                        </div>\n"
"                    `;\n"
"                    list.appendChild(div);\n"
"                });\n"
"            });\n"
"        }\n"
"\n"
"        function delFile(path) {\n"
"            if(confirm(`确认删除 ${path}?`)) {\n"
"                fetch(`/file?delete=${path}`).then(() => loadFiles());\n"
"            }\n"
"        }\n"
"        \n"
"        function renFile(path) {\n"
"            const newName = prompt(`请输入新文件名:`, path);\n"
"            if (newName && newName !== path) {\n"
"                fetch(`/file?rename=${path}&to=${newName}`).then(r => r.text()).then(msg => {\n"
"                    if (msg === \"OK\" || msg.includes(\"success\")) {\n"
"                        loadFiles();\n"
"                    } else {\n"
"                        alert(\"重命名失败: \" + msg);\n"
"                    }\n"
"                });\n"
"            }\n"
"        }\n"
"        \n"
"        // 文件上传函数\n"
"        function uploadFile(event) {\n"
"            event.preventDefault();\n"
"            const fileInput = document.getElementById('file-input');\n"
"            const file = fileInput.files[0];\n"
"            const statusDiv = document.getElementById('upload-status');\n"
"            \n"
"            if (!file) {\n"
"                statusDiv.innerHTML = '<span style=\"color:#dc3545;\">请选择要上传的文件</span>';\n"
"                return;\n"
"            }\n"
"            \n"
"            statusDiv.innerHTML = '<span style=\"color:#ffc107;\">上传中...</span>';\n"
"            \n"
"            const formData = new FormData();\n"
"            formData.append('file', file);\n"
"            \n"
"            fetch('/upload', {\n"
"                method: 'POST',\n"
"                body: formData\n"
"            })\n"
"            .then(response => response.text())\n"
"            .then(result => {\n"
"                if (result.includes('Success') || result.includes('OK')) {\n"
"                    statusDiv.innerHTML = '<span style=\"color:#28a745;\">上传成功！</span>';\n"
"                    setTimeout(loadFiles, 500); // 刷新文件列表\n"
"                    fileInput.value = ''; // 清空文件选择\n"
"                } else {\n"
"                    statusDiv.innerHTML = '<span style=\"color:#dc3545;\">上传失败: ' + result + '</span>';\n"
"                }\n"
"            })\n"
"            .catch(error => {\n"
"                statusDiv.innerHTML = '<span style=\"color:#dc3545;\">上传失败: 网络错误</span>';\n"
"                console.error('Upload error:', error);\n"
"            });\n"
"        }\n"
"    </script>\n"
"</body>\n"
"</html>\n";


// =================== HTTP Server Handler Functions ===================
// (控制相关回调函数保持原样)
static esp_err_t status_handler(httpd_req_t *req) {
    char json[128];
    uint64_t freeBytes = 0;
    uint64_t totalBytes = 0;
    if(SD_MMC.cardSize() > 0) {
        totalBytes = SD_MMC.cardSize() / (1024 * 1024);
        freeBytes = (SD_MMC.cardSize() - SD_MMC.usedBytes()) / (1024 * 1024);
    }
    snprintf(json, sizeof(json), "{\"recording\":%s, \"total\":%llu, \"free\":%llu}", 
             isRecording ? "true" : "false", totalBytes, freeBytes);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, strlen(json));
}

static esp_err_t stream_handler(httpd_req_t *req) {
    camera_fb_t * fb = NULL;
    esp_err_t res = ESP_OK;
    char part_buf[64];
    res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=123456789000000000000987654321");
    if(res != ESP_OK) return res;
    while(true){
        fb = esp_camera_fb_get();
        if (!fb) { res = ESP_FAIL; } else {
            if(res == ESP_OK){
                size_t hlen = snprintf(part_buf, 64, "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
                res = httpd_resp_send_chunk(req, part_buf, hlen);
            }
            if(res == ESP_OK){ res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len); }
            if(res == ESP_OK){ res = httpd_resp_send_chunk(req, "\r\n--123456789000000000000987654321\r\n", 37); }
            esp_camera_fb_return(fb);
        }
        if(res != ESP_OK) break;
    }
    return res;
}

static esp_err_t control_handler(httpd_req_t *req) {
    char buf[100];
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        char var[32]; char val[32];
        if (httpd_query_key_value(buf, "var", var, sizeof(var)) == ESP_OK &&
            httpd_query_key_value(buf, "val", val, sizeof(val)) == ESP_OK) {
            if (strcmp(var, "quality") == 0) {
                int q = atoi(val);
                sensor_t * s = esp_camera_sensor_get();
                if(s) s->set_quality(s, q);
            }
        }
    }
    httpd_resp_send(req, "OK", 2); return ESP_OK;
}

static esp_err_t capture_handler(httpd_req_t *req) {
    char buf[100];
    char filename[64] = "capture.jpg";
    
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        httpd_query_key_value(buf, "filename", filename, sizeof(filename));
    }
    
    // 拍照
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        httpd_resp_send(req, "Camera error", 13);
        return ESP_OK;
    }
    
    // 保存到SD卡
    String dirPath = "/jpg";
    if (!SD_MMC.exists(dirPath)) SD_MMC.mkdir(dirPath);
    String filePath = dirPath + "/" + String(filename);
    
    File file = SD_MMC.open(filePath.c_str(), FILE_WRITE);
    if (!file) {
        esp_camera_fb_return(fb);
        httpd_resp_send(req, "File error", 10);
        return ESP_OK;
    }
    
    file.write(fb->buf, fb->len);
    file.close();
    esp_camera_fb_return(fb);
    
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

static esp_err_t action_handler(httpd_req_t *req) {
    char buf[200]; 
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        char val[32];
        if (httpd_query_key_value(buf, "go", val, sizeof(val)) == ESP_OK) {
            if (strcmp(val, "stop") == 0) { if(isRecording) isRecording = false; }
            else if (strcmp(val, "record") == 0) {
                if(!isRecording) {
                    char dur[16];
                    if (httpd_query_key_value(buf, "duration", dur, sizeof(dur)) == ESP_OK) recordDuration = atoi(dur);
                    memset(recFileName, 0, sizeof(recFileName)); 
                    if (httpd_query_key_value(buf, "name", recFileName, sizeof(recFileName)) != ESP_OK) {
                         snprintf(recFileName, sizeof(recFileName), "DVR_Fallback_%lu", millis());
                    }
                    isRecording = true;
                    recordEndTime = millis() + recordDuration;
                    addDebugInfo("开始录像: " + String(recFileName) + ", 时长: " + String(recordDuration/1000) + "秒");
                }
            }
        }
    }
    httpd_resp_send(req, "OK", 2); return ESP_OK;
}

void listDir(fs::FS &fs, const char * dirname, String &json, bool &first) {
    File root = fs.open(dirname);
    if(!root || !root.isDirectory()) return;
    File file = root.openNextFile();
    while(file){
        if(file.isDirectory()){ listDir(fs, file.path(), json, first); } 
        else {
            if(!first) json += ",";
            String name = String(file.path());
            if(name.startsWith("/")) name = name.substring(1);
            json += "{\"name\":\"" + name + "\",\"size\":" + String(file.size()) + "}";
            first = false;
        }
        file = root.openNextFile();
    }
}

static esp_err_t list_handler(httpd_req_t *req) {
    String json = "["; bool first = true;
    listDir(SD_MMC, "/", json, first);
    json += "]";
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json.c_str(), json.length());
}

static esp_err_t file_handler(httpd_req_t *req) {
    char buf[200]; char path[100] = {0};
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        if (httpd_query_key_value(buf, "delete", path, sizeof(path)) == ESP_OK) {
             String p = "/" + String(path);
             if(SD_MMC.exists(p)) { SD_MMC.remove(p); httpd_resp_send(req, "Deleted", 7); } 
             else { httpd_resp_send(req, "Not Found", 9); }
             return ESP_OK;
        }
        // 重命名处理
        if (httpd_query_key_value(buf, "rename", path, sizeof(path)) == ESP_OK) {
            char toname[100];
            if (httpd_query_key_value(buf, "to", toname, sizeof(toname)) == ESP_OK) {
                String oldPath = "/" + String(path);
                String newPath = "/" + String(toname);
                if (SD_MMC.exists(oldPath) && !SD_MMC.exists(newPath)) {
                    File oldFile = SD_MMC.open(oldPath);
                    File newFile = SD_MMC.open(newPath, FILE_WRITE);
                    uint8_t buf_temp[4096];
                    while (oldFile.available()) {
                        int len = oldFile.read(buf_temp, sizeof(buf_temp));
                        newFile.write(buf_temp, len);
                    }
                    oldFile.close();
                    newFile.close();
                    SD_MMC.remove(oldPath);
                    httpd_resp_send(req, "OK", 2);
                } else {
                    httpd_resp_send(req, "Failed: file not found or target exists", 40);
                }
                return ESP_OK;
            }
        }
        if (httpd_query_key_value(buf, "path", path, sizeof(path)) == ESP_OK) {
            String p = "/" + String(path);
            if(!SD_MMC.exists(p)) return httpd_resp_send_404(req);
            File file = SD_MMC.open(p, "r");
            httpd_resp_set_type(req, "application/octet-stream");
            char disp[128];
            String filenameOnly = String(path);
            int lastSlash = filenameOnly.lastIndexOf('/');
            if(lastSlash != -1) filenameOnly = filenameOnly.substring(lastSlash + 1);
            snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", filenameOnly.c_str());
            httpd_resp_set_hdr(req, "Content-Disposition", disp);
            uint8_t buffer[4096];
            while(file.available()) {
                size_t readSize = file.read(buffer, 4096);
                httpd_resp_send_chunk(req, (const char*)buffer, readSize);
            }
            file.close(); httpd_resp_send_chunk(req, NULL, 0); 
            return ESP_OK;
        }
    }
    return httpd_resp_send_404(req);
}

static esp_err_t upload_handler(httpd_req_t *req) {
    const int BUF_SIZE = 8192;
    char *buf = (char*)malloc(BUF_SIZE);
    if (!buf) { httpd_resp_send(req, "Memory error", 12); return ESP_FAIL; }
    
    int ret, remaining = req->content_len;
    if (remaining > 20 * 1024 * 1024) { free(buf); httpd_resp_send(req, "File too large", 14); return ESP_FAIL; }
    
    int received = httpd_req_recv(req, buf, BUF_SIZE);
    if (received <= 0) { free(buf); return ESP_FAIL; }
    
    String filename = ""; char *filename_ptr = strstr(buf, "filename=\"");
    if (filename_ptr) {
        filename_ptr += 10; char *end_ptr = strchr(filename_ptr, '"');
        if (end_ptr) { *end_ptr = 0; filename = String(filename_ptr); *end_ptr = '"'; }
    }
    if (filename == "") { filename = "upload_" + String(millis()) + ".bin"; }
    
    // 查找文件内容开始位置
    char *body_start = strstr(buf, "\r\n\r\n");
    if (!body_start) { free(buf); httpd_resp_send(req, "Parse error", 11); return ESP_FAIL; }
    body_start += 4; 
    int header_len = body_start - buf; 
    int data_len_in_buf = received - header_len;
    
    // 根据扩展名创建目录
    String ext = "other"; int dotIndex = filename.lastIndexOf('.');
    if (dotIndex != -1) { ext = filename.substring(dotIndex + 1); ext.toLowerCase(); }
    String dirPath = "/" + ext;
    if (!SD_MMC.exists(dirPath)) { SD_MMC.mkdir(dirPath); }
    String finalPath = dirPath + "/" + filename;
    
    File file = SD_MMC.open(finalPath, FILE_WRITE);
    if (!file) { free(buf); httpd_resp_send(req, "Create file failed", 18); return ESP_FAIL; }
    
    if (data_len_in_buf > 0) { file.write((uint8_t*)body_start, data_len_in_buf); }
    remaining -= received; 
    
    while (remaining > 0) {
        ret = httpd_req_recv(req, buf, (remaining < BUF_SIZE) ? remaining : BUF_SIZE);
        if (ret <= 0) { file.close(); free(buf); return ESP_FAIL; }
        file.write((uint8_t*)buf, ret); remaining -= ret;
    }
    file.close(); 
    free(buf);
    httpd_resp_send(req, "OK", 2); 
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t ota_debug_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, ota_debug_info.c_str(), ota_debug_info.length());
}

static esp_err_t debug_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, debug_info.c_str(), debug_info.length());
}

static esp_err_t debug_page_handler(httpd_req_t *req) {
    const char* DEBUG_PAGE_HTML = 
"<!DOCTYPE html>\n"
"<html lang=\"zh-CN\">\n"
"<head>\n"
"    <meta charset=\"UTF-8\">\n"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
"    <title>系统调试信息 - ESP32-S3</title>\n"
"    <style>\n"
"        * { box-sizing: border-box; margin: 0; padding: 0; }\n"
"        body { \n"
"            background: #0d1117; \n"
"            color: #c9d1d9; \n"
"            font-family: 'Consolas', 'Monaco', monospace; \n"
"            padding: 15px; \n"
"            min-height: 100vh;\n"
"        }\n"
"        .header { \n"
"            display: flex; \n"
"            justify-content: space-between; \n"
"            align-items: center; \n"
"            margin-bottom: 15px;\n"
"            padding-bottom: 15px;\n"
"            border-bottom: 1px solid #30363d;\n"
"        }\n"
"        .title { font-size: 18px; color: #58a6ff; }\n"
"        .btn-group { display: flex; gap: 10px; }\n"
"        .btn { \n"
"            padding: 8px 16px; \n"
"            border: none; \n"
"            border-radius: 6px; \n"
"            cursor: pointer; \n"
"            font-size: 14px;\n"
"            transition: 0.2s;\n"
"        }\n"
"        .btn-primary { background: #238636; color: white; }\n"
"        .btn-primary:hover { background: #2ea043; }\n"
"        .btn-secondary { background: #21262d; color: #c9d1d9; border: 1px solid #30363d; }\n"
"        .btn-secondary:hover { background: #30363d; }\n"
"        .btn:active { transform: scale(0.98); }\n"
"        #debug-console { \n"
"            background: #161b22; \n"
"            border: 1px solid #30363d; \n"
"            border-radius: 6px; \n"
"            padding: 15px; \n"
"            height: calc(100vh - 100px); \n"
"            overflow-y: auto; \n"
"            white-space: pre-wrap; \n"
"            word-wrap: break-word;\n"
"            font-size: 13px;\n"
"            line-height: 1.5;\n"
"        }\n"
"        .info { color: #8b949e; font-size: 12px; margin-top: 10px; }\n"
"    </style>\n"
"</head>\n"
"<body>\n"
"    <div class=\"header\">\n"
"        <div class=\"title\">🔧 系统调试信息</div>\n"
"        <div class=\"btn-group\">\n"
"            <button class=\"btn btn-secondary\" onclick=\"copyDebug()\">📋 复制全部</button>\n"
"            <button class=\"btn btn-secondary\" onclick=\"clearDebug()\">🗑️ 清空</button>\n"
"            <button class=\"btn btn-primary\" onclick=\"location.href='/'\">🏠 返回主页</button>\n"
"        </div>\n"
"    </div>\n"
"    <div id=\"debug-console\">Loading...</div>\n"
"    <div class=\"info\">自动刷新间隔: 1秒 | 最后更新: <span id=\"last-update\">--</span></div>\n"
"\n"
"    <script>\n"
"        const consoleEl = document.getElementById('debug-console');\n"
"        const lastUpdateEl = document.getElementById('last-update');\n"
"        let lastText = '';\n"
"\n"
"        function loadDebug() {\n"
"            fetch('/debug')\n"
"                .then(r => r.text())\n"
"                .then(text => {\n"
"                    if (text !== lastText) {\n"
"                        consoleEl.innerText = text;\n"
"                        consoleEl.scrollTop = consoleEl.scrollHeight;\n"
"                        lastText = text;\n"
"                    }\n"
"                    lastUpdateEl.innerText = new Date().toLocaleTimeString();\n"
"                });\n"
"        }\n"
"\n"
"        function copyDebug() {\n"
"            const text = consoleEl.innerText;\n"
"            navigator.clipboard.writeText(text).then(() => {\n"
"                alert('已复制到剪贴板!');\n"
"            }).catch(err => {\n"
"                console.error('复制失败:', err);\n"
"            });\n"
"        }\n"
"\n"
"        function clearDebug() {\n"
"            if(confirm('确定要清空调试信息吗?')) {\n"
"                consoleEl.innerText = '';\n"
"                lastText = '';\n"
"            }\n"
"        }\n"
"\n"
"        loadDebug();\n"
"        setInterval(loadDebug, 1000);\n"
"    </script>\n"
"</body>\n"
"</html>\n";
    
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, DEBUG_PAGE_HTML, strlen(DEBUG_PAGE_HTML));
}

// ================= 相册页面 =================

static esp_err_t gallery_handler(httpd_req_t *req) {
    const char* GALLERY_HTML = 
"<!DOCTYPE html>\n"
"<html lang=\"zh-CN\">\n"
"<head>\n"
"    <meta charset=\"UTF-8\">\n"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
"    <title>相册 - ESP32-S3</title>\n"
"    <style>\n"
"        * { box-sizing: border-box; margin: 0; padding: 0; }\n"
"        body { \n"
"            background: #0d1117; \n"
"            color: #c9d1d9; \n"
"            font-family: sans-serif; \n"
"            padding: 15px;\n"
"            min-height: 100vh;\n"
"        }\n"
"        .header { \n"
"            display: flex; \n"
"            justify-content: space-between; \n"
"            align-items: center; \n"
"            margin-bottom: 20px;\n"
"            padding-bottom: 15px;\n"
"            border-bottom: 1px solid #30363d;\n"
"        }\n"
"        .title { font-size: 20px; color: #e83e8c; }\n"
"        .btn { \n"
"            padding: 8px 16px; \n"
"            border: none; \n"
"            border-radius: 6px; \n"
"            cursor: pointer; \n"
"            font-size: 14px;\n"
"            text-decoration: none;\n"
"            display: inline-block;\n"
"        }\n"
"        .btn-primary { background: #238636; color: white; }\n"
"        .btn-secondary { background: #21262d; color: #c9d1d9; border: 1px solid #30363d; }\n"
"        \n"
"        .gallery-grid {\n"
"            display: grid;\n"
"            grid-template-columns: repeat(auto-fill, minmax(150px, 1fr));\n"
"            gap: 15px;\n"
"            padding: 10px 0;\n"
"        }\n"
"        \n"
"        .gallery-item {\n"
"            position: relative;\n"
"            aspect-ratio: 1;\n"
"            background: #161b22;\n"
"            border-radius: 8px;\n"
"            overflow: hidden;\n"
"            cursor: pointer;\n"
"            transition: transform 0.2s;\n"
"        }\n"
"        .gallery-item:hover {\n"
"            transform: scale(1.05);\n"
"        }\n"
"        .gallery-item img, .gallery-item video {\n"
"            width: 100%;\n"
"            height: 100%;\n"
"            object-fit: cover;\n"
"        }\n"
"        .gallery-item .overlay {\n"
"            position: absolute;\n"
"            bottom: 0;\n"
"            left: 0;\n"
"            right: 0;\n"
"            background: linear-gradient(transparent, rgba(0,0,0,0.8));\n"
"            padding: 30px 10px 10px;\n"
"            font-size: 12px;\n"
"            white-space: nowrap;\n"
"            overflow: hidden;\n"
"            text-overflow: ellipsis;\n"
"        }\n"
"        .gallery-item .badge {\n"
"            position: absolute;\n"
"            top: 8px;\n"
"            right: 8px;\n"
"            background: rgba(0,0,0,0.6);\n"
"            padding: 3px 8px;\n"
"            border-radius: 4px;\n"
"            font-size: 11px;\n"
"        }\n"
"        .badge-video { background: #e83e8c; }\n"
"        .badge-image { background: #238636; }\n"
"        \n"
"        /* 预览模态框 */\n"
"        .modal {\n"
"            display: none;\n"
"            position: fixed;\n"
"            top: 0;\n"
"            left: 0;\n"
"            width: 100%;\n"
"            height: 100%;\n"
"            background: rgba(0,0,0,0.95);\n"
"            z-index: 1000;\n"
"            justify-content: center;\n"
"            align-items: center;\n"
"        }\n"
"        .modal.active { display: flex; }\n"
"        .modal-content {\n"
"            max-width: 90%;\n"
"            max-height: 90%;\n"
"        }\n"
"        .modal-content img, .modal-content video {\n"
"            max-width: 100%;\n"
"            max-height: 90vh;\n"
"        }\n"
"        .modal-close {\n"
"            position: absolute;\n"
"            top: 20px;\n"
"            right: 20px;\n"
"            color: white;\n"
"            font-size: 30px;\n"
"            cursor: pointer;\n"
"            padding: 10px;\n"
"            z-index: 1001;\n"
"        }\n"
"        .modal-nav {\n"
"            position: absolute;\n"
"            top: 50%;\n"
"            transform: translateY(-50%);\n"
"            background: rgba(0,0,0,0.5);\n"
"            color: white;\n"
"            font-size: 30px;\n"
"            padding: 20px 15px;\n"
"            cursor: pointer;\n"
"            user-select: none;\n"
"            z-index: 1001;\n"
"        }\n"
"        .modal-prev { left: 10px; border-radius: 0 5px 5px 0; }\n"
"        .modal-next { right: 10px; border-radius: 5px 0 0 5px; }\n"
"        .modal-nav:hover { background: rgba(0,0,0,0.8); }\n"
"        .modal-info {\n"
"            position: absolute;\n"
"            bottom: 20px;\n"
"            left: 50%;\n"
"            transform: translateX(-50%);\n"
"            color: white;\n"
"            background: rgba(0,0,0,0.7);\n"
"            padding: 10px 20px;\n"
"            border-radius: 20px;\n"
"        }\n"
"        .empty {\n"
"            text-align: center;\n"
"            padding: 50px;\n"
"            color: #8b949e;\n"
"        }\n"
"    </style>\n"
"</head>\n"
"<body>\n"
"    <div class=\"header\">\n"
"        <div class=\"title\">🖼️ 相册</div>\n"
"        <div>\n"
"            <button id=\"select-mode-btn\" class=\"btn btn-secondary\" onclick=\"toggleSelectMode()\">☑ 选择</button>\n"
"            <button id=\"select-all-btn\" class=\"btn btn-secondary\" onclick=\"selectAll()\" style=\"display:none; margin-left:5px;\">全选</button>\n"
"            <button id=\"delete-selected-btn\" class=\"btn btn-secondary\" onclick=\"deleteSelected()\" style=\"display:none; margin-left:5px;\">🗑 删除</button>\n"
"            <a href=\"/\" class=\"btn btn-secondary\" style=\"margin-left:5px;\">🏠</a>\n"
"        </div>\n"
"    </div>\n"
"\n"
"    <!-- 筛选按钮 -->\n"
"    <div style=\"margin-bottom:15px; display:flex; gap:10px;\">\n"
"        <button id=\"filter-all\" class=\"btn btn-primary\" onclick=\"setFilter('all')\" style=\"flex:1;\">全部</button>\n"
"        <button id=\"filter-image\" class=\"btn btn-secondary\" onclick=\"setFilter('image')\" style=\"flex:1;\">📷 照片</button>\n"
"        <button id=\"filter-video\" class=\"btn btn-secondary\" onclick=\"setFilter('video')\" style=\"flex:1;\">🎥 视频</button>\n"
"    </div>\n"
"\n"
"    <div id=\"gallery\" class=\"gallery-grid\"></div>\n"
"    <div id=\"empty\" class=\"empty\" style=\"display:none;\">暂无照片和视频</div>\n"
"\n"
"    <!-- 预览模态框 -->\n"
"    <div id=\"modal\" class=\"modal\" onclick=\"closeModal(event)\">\n"
"        <span class=\"modal-close\">&times;</span>\n"
"        <div id=\"modal-content\" class=\"modal-content\" onclick=\"event.stopPropagation()\"></div>\n"
"        <div id=\"modal-info\" class=\"modal-info\"></div>\n"
"    </div>\n"
"\n"
"    <script>\n"
"        const gallery = document.getElementById('gallery');\n"
"        const modal = document.getElementById('modal');\n"
"        const modalContent = document.getElementById('modal-content');\n"
"        const modalInfo = document.getElementById('modal-info');\n"
"        const emptyDiv = document.getElementById('empty');\n"
"        let allMediaFiles = [];\n"
"        let currentFilter = 'all';\n"
"        let selectMode = false;\n"
"        let selectedFiles = new Set();\n"
"        let currentIndex = 0;\n"
"        let filteredFiles = [];\n"
"        \n"
"        // 批量选择模式\n"
"        function toggleSelectMode() {\n"
"            selectMode = !selectMode;\n"
"            selectedFiles.clear();\n"
"            document.getElementById('select-mode-btn').innerText = selectMode ? '☑ 已选择' : '☑ 选择';\n"
"            document.getElementById('select-mode-btn').className = selectMode ? 'btn btn-primary' : 'btn btn-secondary';\n"
"            document.getElementById('delete-selected-btn').style.display = selectMode ? 'inline-block' : 'none';\n"
"            document.getElementById('select-all-btn').style.display = selectMode ? 'inline-block' : 'none';\n"
"            renderGallery();\n"
"        }\n"
"        \n"
"        function toggleSelect(fileName, event) {\n"
"            event.stopPropagation();\n"
"            if (selectedFiles.has(fileName)) {\n"
"                selectedFiles.delete(fileName);\n"
"            } else {\n"
"                selectedFiles.add(fileName);\n"
"            }\n"
"            renderGallery();\n"
"        }\n"
"        \n"
"        function selectAll() {\n"
"            // 如果全部已选中，则取消全选，否则全选\n"
"            if (selectedFiles.size === filteredFiles.length) {\n"
"                selectedFiles.clear();\n"
"            } else {\n"
"                filteredFiles.forEach(f => selectedFiles.add(f.name));\n"
"            }\n"
"            renderGallery();\n"
"        }\n"
"        \n"
"        async function deleteSelected() {\n"
"            if (selectedFiles.size === 0) return;\n"
"            if (!confirm(`确认删除选中的 ${selectedFiles.size} 个文件?`)) return;\n"
"            \n"
"            let success = 0, failed = 0;\n"
"            for (let filename of selectedFiles) {\n"
"                try {\n"
"                    const res = await fetch(`/file?delete=${filename}`);\n"
"                    if (res.ok) success++;\n"
"                    else failed++;\n"
"                } catch { failed++; }\n"
"            }\n"
"            alert(`删除完成: 成功 ${success}, 失败 ${failed}`);\n"
"            selectMode = false;\n"
"            toggleSelectMode();\n"
"            loadGallery();\n"
"        }\n"
"        \n"
"        // 滑动浏览\n"
"        function showPrev() {\n"
"            if (currentIndex > 0) {\n"
"                currentIndex--;\n"
"                showCurrentItem();\n"
"            }\n"
"        }\n"
"        \n"
"        function showNext() {\n"
"            if (currentIndex < filteredFiles.length - 1) {\n"
"                currentIndex++;\n"
"                showCurrentItem();\n"
"            }\n"
"        }\n"
"        \n"
"        function showCurrentItem() {\n"
"            const file = filteredFiles[currentIndex];\n"
"            const ext = file.name.toLowerCase().split('.').pop();\n"
"            const isVideo = ['mp4', 'avi', 'mov', 'mkv', '3gp', 'mjpeg', 'mjpg'].includes(ext);\n"
"            const isMjpg = ['mjpeg', 'mjpg'].includes(ext);\n"
"            \n"
"            if (isVideo) {\n"
"                if (isMjpg) {\n"
"                    modalContent.innerHTML = `<img src=\"/file?path=${file.name}\" style=\"max-width:100%;max-height:90vh;\">`;\n"
"                } else {\n"
"                    modalContent.innerHTML = `<video src=\"/file?path=${file.name}\" controls autoplay style=\"max-width:100%;max-height:90vh;\"></video>`;\n"
"                }\n"
"            } else {\n"
"                modalContent.innerHTML = `<img src=\"/file?path=${file.name}\" style=\"max-width:100%;max-height:90vh;\">`;\n"
"            }\n"
"            modalInfo.textContent = `${currentIndex + 1} / ${filteredFiles.length} - ${file.name}`;\n"
"        }\n"
"        \n"
"        // 筛选功能\n"
"        function setFilter(type) {\n"
"            currentFilter = type;\n"
"            document.getElementById('filter-all').className = type === 'all' ? 'btn btn-primary' : 'btn btn-secondary';\n"
"            document.getElementById('filter-image').className = type === 'image' ? 'btn btn-primary' : 'btn btn-secondary';\n"
"            document.getElementById('filter-video').className = type === 'video' ? 'btn btn-primary' : 'btn btn-secondary';\n"
"            renderGallery();\n"
"        }\n"
"        \n"
"        function renderGallery() {\n"
"            filteredFiles = allMediaFiles;\n"
"            if (currentFilter === 'image') {\n"
"                filteredFiles = allMediaFiles.filter(f => {\n"
"                    const ext = f.name.toLowerCase().split('.').pop();\n"
"                    return ['jpg', 'jpeg', 'png', 'gif', 'bmp', 'webp'].includes(ext);\n"
"                });\n"
"            } else if (currentFilter === 'video') {\n"
"                filteredFiles = allMediaFiles.filter(f => {\n"
"                    const ext = f.name.toLowerCase().split('.').pop();\n"
"                    return ['mp4', 'avi', 'mov', 'mkv', '3gp', 'mjpeg', 'mjpg'].includes(ext);\n"
"                });\n"
"            }\n"
"            \n"
"            if (filteredFiles.length === 0) {\n"
"                gallery.innerHTML = '';\n"
"                emptyDiv.style.display = 'block';\n"
"                emptyDiv.textContent = currentFilter === 'all' ? '暂无照片和视频' : (currentFilter === 'image' ? '暂无照片' : '暂无视频');\n"
"                return;\n"
"            }\n"
"            \n"
"            emptyDiv.style.display = 'none';\n"
"            gallery.innerHTML = '';\n"
"            filteredFiles.forEach((file, idx) => {\n"
"                const ext = file.name.toLowerCase().split('.').pop();\n"
"                const isVideo = ['mp4', 'avi', 'mov', 'mkv', '3gp', 'mjpeg', 'mjpg'].includes(ext);\n"
"                const isSel = selectedFiles.has(file.name);\n"
"                \n"
"                const div = document.createElement('div');\n"
"                div.className = 'gallery-item' + (isSel ? ' gallery-selected' : '');\n"
"                // 点击逻辑：选择模式下点击选中，否则打开预览\n"
"                div.onclick = () => {\n"
"                    if (selectMode) {\n"
"                        toggleSelect(file.name, event || {stopPropagation:()=>{}});\n"
"                    } else {\n"
"                        currentIndex = idx; openPreview(file.name, isVideo);\n"
"                    }\n"
"                };\n"
"                \n"
"                let badgeClass = isVideo ? 'badge-video' : 'badge-image';\n"
"                let badgeText = isVideo ? '🎥' : '📷';\n"
"                \n"
"                let checkbox = selectMode ? \n"
"                    `<div class=\"gallery-checkbox\" onclick=\"toggleSelect('${file.name}', event)\" style=\"position:absolute;top:5px;left:5px;width:24px;height:24px;background:${isSel?'#28a745':'rgba(0,0,0,0.5)'};border-radius:50%;display:flex;align-items:center;justify-content:center;font-size:14px;z-index:10;\">${isSel?'✓':''}</div>` : '';\n"
"                \n"
"                div.innerHTML = checkbox + `\n"
"                    <img src=\"/file?path=${file.name}\" alt=\"${file.name}\" loading=\"lazy\"\n"
"                         onerror=\"this.style.display='none';this.nextElementSibling.style.display='flex';\">\n"
"                    <div style=\"display:none;width:100%;height:100%;justify-content:center;align-items:center;background:#21262d;\">\n"
"                        <span style=\"font-size:40px;\">${isVideo ? '🎥' : '📷'}</span>\n"
"                    </div>\n"
"                    <span class=\"badge ${badgeClass}\">${badgeText}</span>\n"
"                    <div class=\"overlay\">${file.name}</div>\n"
"                `;\n"
"                gallery.appendChild(div);\n"
"            });\n"
"        }\n"
"        \n"
"        // 加载文件列表\n"
"        async function loadGallery() {\n"
"            try {\n"
"                const response = await fetch('/list');\n"
"                const files = await response.json();\n"
"                \n"
"                // 过滤图片和视频\n"
"                allMediaFiles = files.filter(f => {\n"
"                    const ext = f.name.toLowerCase().split('.').pop();\n"
"                    return ['jpg', 'jpeg', 'png', 'gif', 'bmp', 'webp', 'mp4', 'avi', 'mov', 'mkv', '3gp'].includes(ext);\n"
"                });\n"
"                \n"
"                // 按时间排序（新的在前）\n"
"                allMediaFiles.sort((a, b) => b.size - a.size);\n"
"                \n"
"                renderGallery();\n"
"            } catch (err) {\n"
"                console.error(err);\n"
"                emptyDiv.style.display = 'block';\n"
"                emptyDiv.textContent = '加载失败: ' + err;\n"
"            }\n"
"        }\n"
"        \n"
"        // 打开预览\n"
"        function openPreview(filename, isVideo) {\n"
"            event.stopPropagation();\n"
"            \n"
"            if (isVideo) {\n"
"                modalContent.innerHTML = `\n"
"                    <video src=\"/file?path=${filename}\" controls autoplay></video>\n"
"                `;\n"
"            } else {\n"
"                modalContent.innerHTML = `\n"
"                    <img src=\"/file?path=${filename}\" alt=\"${filename}\">\n"
"                `;\n"
"            }\n"
"            \n"
"            modalInfo.textContent = filename;\n"
"            modal.classList.add('active');\n"
"        }\n"
"        \n"
"        // 关闭预览\n"
"        function closeModal() {\n"
"            modal.classList.remove('active');\n"
"            modalContent.innerHTML = '';\n"
"        }\n"
"        \n"
"        // ESC键关闭\n"
"        document.addEventListener('keydown', (e) => {\n"
"            if (e.key === 'Escape') closeModal();\n"
"        });\n"
"        \n"
"        // 加载\n"
"        loadGallery();\n"
"    </script>\n"
"</body>\n"
"</html>\n";
    
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, GALLERY_HTML, strlen(GALLERY_HTML));
}

// ================= 串口调试页面 =================

// STM32 命令缓冲区
static char stm32_cmd_buf[64] = {0};
static char stm32_response_buf[2048] = {0};
static uint32_t stm32_response_len = 0;

// 发送命令到 STM32 并获取响应
void sendCommandToSTM32(const char* cmd) {
    // 发送命令包到 STM32
    uint8_t cmd_packet[32];
    memset(cmd_packet, 0, 32);
    cmd_packet[0] = PROTOCOL_HEAD;
    cmd_packet[1] = PKT_TYPE_CMD;
    cmd_packet[2] = ACK_NONE;
    cmd_packet[3] = 0;  // wifi_status
    cmd_packet[4] = 0;  // sd_status
    cmd_packet[5] = 201; // cmd_id = 201 表示文本命令
    
    // 将命令文本复制到 packet 的 data 字段
    // Payload_Control_t 结构中 cmd_id 后面是 server_time (4字节)，然后是 reserved
    // 我们可以使用 reserved 空间来传输命令文本
    uint8_t cmd_len = strlen(cmd);
    if (cmd_len > 20) cmd_len = 20;
    memcpy(&cmd_packet[10], cmd, cmd_len);
    cmd_packet[10 + cmd_len] = '\0';
    
    // 计算校验和 (data 部分 27 字节)
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += cmd_packet[3 + i];
    }
    cmd_packet[30] = checksum;
    cmd_packet[31] = PROTOCOL_TAIL;
    
    // 调试：打印发送的数据包完整内容到网页debug页面
    char debugHex[150];
    snprintf(debugHex, sizeof(debugHex), "[Serial] Packet: ");
    for (int i = 0; i < 10; i++) {  // 打印前10个字节
        char tmp[10];
        snprintf(tmp, sizeof(tmp), "%02X ", cmd_packet[i]);
        strncat(debugHex, tmp, 10);
    }
    strncat(debugHex, "...", 4);
    addDebugInfo(debugHex);
    
    // 发送到 STM32 (用 Serial，不是 Serial2！)
    Serial.write(cmd_packet, 32);
    
    addDebugInfo("[Serial] CMD sent: " + String(cmd));
}

// 串口调试页面 Handler
static esp_err_t serial_debug_handler(httpd_req_t *req) {
    const char* SERIAL_DEBUG_HTML = 
"<!DOCTYPE html>\n"
"<html lang=\"zh-CN\">\n"
"<head>\n"
"    <meta charset=\"UTF-8\">\n"
"    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
"    <title>串口调试 - ESP32-S3</title>\n"
"    <style>\n"
"        * { box-sizing: border-box; margin: 0; padding: 0; }\n"
"        body { \n"
"            background: #0d1117; \n"
"            color: #c9d1d9; \n"
"            font-family: 'Consolas', 'Monaco', monospace; \n"
"            padding: 15px; \n"
"            min-height: 100vh;\n"
"        }\n"
"        .header { \n"
"            display: flex; \n"
"            justify-content: space-between; \n"
"            align-items: center; \n"
"            margin-bottom: 15px;\n"
"            padding-bottom: 15px;\n"
"            border-bottom: 1px solid #30363d;\n"
"        }\n"
"        .title { font-size: 18px; color: #6f42c1; }\n"
"        .btn { \n"
"            padding: 8px 16px; \n"
"            border: none; \n"
"            border-radius: 6px; \n"
"            cursor: pointer; \n"
"            font-size: 14px;\n"
"            transition: 0.2s;\n"
"        }\n"
"        .btn-primary { background: #238636; color: white; }\n"
"        .btn-primary:hover { background: #2ea043; }\n"
"        .btn-secondary { background: #21262d; color: #c9d1d9; border: 1px solid #30363d; }\n"
"        .btn-secondary:hover { background: #30363d; }\n"
"        .input-group { display: flex; gap: 10px; margin-bottom: 15px; }\n"
"        #cmd-input { \n"
"            flex: 1;\n"
"            padding: 10px 15px; \n"
"            background: #161b22; \n"
"            border: 1px solid #30363d; \n"
"            border-radius: 6px; \n"
"            color: #c9d1d9; \n"
"            font-family: 'Consolas', monospace;\n"
"            font-size: 14px;\n"
"        }\n"
"        #cmd-input:focus { outline: none; border-color: #6f42c1; }\n"
"        #response { \n"
"            background: #161b22; \n"
"            border: 1px solid #30363d; \n"
"            border-radius: 6px; \n"
"            padding: 15px; \n"
"            height: calc(100vh - 200px); \n"
"            overflow-y: auto; \n"
"            white-space: pre-wrap; \n"
"            word-wrap: break-word;\n"
"            font-size: 13px;\n"
"            line-height: 1.5;\n"
"        }\n"
"        .quick-commands { display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 15px; }\n"
"        .quick-btn { \n"
"            padding: 6px 12px; \n"
"            background: #21262d; \n"
"            border: 1px solid #30363d; \n"
"            border-radius: 4px; \n"
"            color: #c9d1d9; \n"
"            cursor: pointer; \n"
"            font-size: 12px;\n"
"        }\n"
"        .quick-btn:hover { background: #30363d; }\n"
"        .info { color: #8b949e; font-size: 12px; margin-top: 10px; }\n"
"    </style>\n"
"</head>\n"
"<body>\n"
"    <div class=\"header\">\n"
"        <div class=\"title\">🔌 串口调试 (STM32)</div>\n"
"        <button class=\"btn btn-secondary\" onclick=\"location.href='/'\">🏠 返回主页</button>\n"
"    </div>\n"
"\n"
"    <div class=\"quick-commands\">\n"
"        <button class=\"quick-btn\" onclick=\"sendCmd('top')\">top</button>\n"
"        <button class=\"quick-btn\" onclick=\"sendCmd('ls')\">ls</button>\n"
"        <button class=\"quick-btn\" onclick=\"sendCmd('cfg')\">cfg</button>\n"
"        <button class=\"quick-btn\" onclick=\"sendCmd('a')\">a</button>\n"
"        <button class=\"quick-btn\" onclick=\"sendCmd('task')\">task</button>\n"
"    </div>\n"
"\n"
"    <div class=\"input-group\">\n"
"        <input type=\"text\" id=\"cmd-input\" placeholder=\"输入命令...\" onkeypress=\"if(event.key==='Enter')sendCmdDirect()\">\n"
"        <button class=\"btn btn-primary\" onclick=\"sendCmdDirect()\">发送</button>\n"
"        <button class=\"btn btn-secondary\" onclick=\"clearResponse()\">清空</button>\n"
"    </div>\n"
"\n"
"    <div id=\"response\">连接中...</div>\n"
"    <div class=\"info\">可用命令: top, ls, dir, rm, cfg, a, task, ps 等 | 自动刷新间隔: 2秒</div>\n"
"\n"
"    <script>\n"
"        const responseEl = document.getElementById('response');\n"
"        let responseText = '';\n"
"\n"
"        function sendCmdDirect() {\n"
"            const cmd = document.getElementById('cmd-input').value.trim();\n"
"            if (!cmd) return;\n"
"            sendCmd(cmd);\n"
"            document.getElementById('cmd-input').value = '';\n"
"        }\n"
"\n"
"        function sendCmd(cmd) {\n"
"            responseEl.innerText = '发送中: ' + cmd + '...';\n"
"            fetch('/serial_send?cmd=' + encodeURIComponent(cmd))\n"
"                .then(r => r.text())\n"
"                .then(text => {\n"
"                    responseText += '> ' + cmd + '\\n' + text + '\\n';\n"
"                    responseEl.innerText = responseText;\n"
"                    responseEl.scrollTop = responseEl.scrollHeight;\n"
"                })\n"
"                .catch(err => {\n"
"                    responseEl.innerText = '发送失败: ' + err;\n"
"                });\n"
"        }\n"
"\n"
"        function clearResponse() {\n"
"            responseText = '';\n"
"            responseEl.innerText = '';\n"
"        }\n"
"\n"
"        function loadResponse() {\n"
"            fetch('/serial_response')\n"
"                .then(r => r.text())\n"
"                .then(text => {\n"
"                    if (text && text !== responseText.substring(responseText.length - 200)) {\n"
"                        responseText += text;\n"
"                        responseEl.innerText = responseText;\n"
"                        responseEl.scrollTop = responseEl.scrollHeight;\n"
"                    }\n"
"                });\n"
"        }\n"
"\n"
"        // 初始加载\n"
"        loadResponse();\n"
"        setInterval(loadResponse, 2000);\n"
"    </script>\n"
"</body>\n"
"</html>\n";
    
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, SERIAL_DEBUG_HTML, strlen(SERIAL_DEBUG_HTML));
}

// 发送命令 Handler
static esp_err_t serial_send_handler(httpd_req_t *req) {
    char buf[64];
    
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        char cmd[64];
        if (httpd_query_key_value(buf, "cmd", cmd, sizeof(cmd)) == ESP_OK) {
            // 发送命令到 STM32
            sendCommandToSTM32(cmd);
            
            // 直接返回，不等待响应
            httpd_resp_send(req, "OK", 2);
            return ESP_OK;
        }
    }
    httpd_resp_send(req, "Error", 5);
    return ESP_OK;
}

// 获取响应 Handler
static esp_err_t serial_response_handler(httpd_req_t *req) {
    if (stm32_response_len > 0) {
        httpd_resp_send(req, stm32_response_buf, stm32_response_len);
        stm32_response_len = 0;
    } else {
        httpd_resp_send(req, "", 0);
    }
    return ESP_OK;
}

void startCameraServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 16384; config.server_port = 80; config.max_uri_handlers = 15; config.recv_wait_timeout = 30000; 
    httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL };
    httpd_uri_t ota_debug_uri = { .uri = "/ota_debug", .method = HTTP_GET, .handler = ota_debug_handler, .user_ctx = NULL };
    httpd_uri_t debug_uri = { .uri = "/debug", .method = HTTP_GET, .handler = debug_handler, .user_ctx = NULL };
    httpd_uri_t debug_page_uri = { .uri = "/debug_page", .method = HTTP_GET, .handler = debug_page_handler, .user_ctx = NULL };
    httpd_uri_t gallery_uri = { .uri = "/gallery", .method = HTTP_GET, .handler = gallery_handler, .user_ctx = NULL };
    httpd_uri_t control_uri = { .uri = "/control", .method = HTTP_GET, .handler = control_handler, .user_ctx = NULL };
    httpd_uri_t action_uri = { .uri = "/action", .method = HTTP_GET, .handler = action_handler, .user_ctx = NULL };
    httpd_uri_t status_uri = { .uri = "/status", .method = HTTP_GET, .handler = status_handler, .user_ctx = NULL };
    httpd_uri_t list_uri = { .uri = "/list", .method = HTTP_GET, .handler = list_handler, .user_ctx = NULL };
    httpd_uri_t file_uri = { .uri = "/file", .method = HTTP_GET, .handler = file_handler, .user_ctx = NULL };
    httpd_uri_t upload_uri = { .uri = "/upload", .method = HTTP_POST, .handler = upload_handler, .user_ctx = NULL };
    httpd_uri_t capture_uri = { .uri = "/capture", .method = HTTP_GET, .handler = capture_handler, .user_ctx = NULL };
    httpd_uri_t serial_debug_uri = { .uri = "/serial_debug", .method = HTTP_GET, .handler = serial_debug_handler, .user_ctx = NULL };
    httpd_uri_t serial_send_uri = { .uri = "/serial_send", .method = HTTP_GET, .handler = serial_send_handler, .user_ctx = NULL };
    httpd_uri_t serial_response_uri = { .uri = "/serial_response", .method = HTTP_GET, .handler = serial_response_handler, .user_ctx = NULL };
    if (httpd_start(&camera_httpd, &config) == ESP_OK) {
        httpd_register_uri_handler(camera_httpd, &index_uri);
        httpd_register_uri_handler(camera_httpd, &ota_debug_uri);
        httpd_register_uri_handler(camera_httpd, &debug_uri);
        httpd_register_uri_handler(camera_httpd, &debug_page_uri);
        httpd_register_uri_handler(camera_httpd, &gallery_uri);
        httpd_register_uri_handler(camera_httpd, &control_uri);
        httpd_register_uri_handler(camera_httpd, &action_uri);
        httpd_register_uri_handler(camera_httpd, &status_uri);
        httpd_register_uri_handler(camera_httpd, &list_uri);
        httpd_register_uri_handler(camera_httpd, &file_uri);
        httpd_register_uri_handler(camera_httpd, &upload_uri);
        httpd_register_uri_handler(camera_httpd, &capture_uri);
        httpd_register_uri_handler(camera_httpd, &serial_debug_uri);
        httpd_register_uri_handler(camera_httpd, &serial_send_uri);
        httpd_register_uri_handler(camera_httpd, &serial_response_uri);
    }
    config.server_port = 81; config.ctrl_port = 32769; config.stack_size = 4096; 
    httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
    if (httpd_start(&stream_httpd, &config) == ESP_OK) {
        httpd_register_uri_handler(stream_httpd, &stream_uri);
    }
}

/* ================= Helper Functions ================= */

void setup_wifi() {
  // 1. 强制清理 ESP32 底层可能卡死的遗留网络状态
  WiFi.disconnect(true);
  delay(500); 
  
  WiFi.mode(WIFI_STA);

  // 2. 检查 MAC 地址
  String mac = WiFi.macAddress();
  if (mac == "00:00:00:00:00:00") {
    // 尝试重启WiFi硬件
    WiFi.disconnect(true);
    delay(1000);
    WiFi.mode(WIFI_OFF);
    delay(1000);
    WiFi.mode(WIFI_STA);
    delay(1000);
  }

  WiFi.begin(ssid, password);
  
  int retry_count = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(2000);
    retry_count++;
    
    // 3. 超时自愈：如果 60 秒都连不上，直接软重启板子重新跑
    if (retry_count > 30) {
      delay(1000);
      ESP.restart();
    }
  }
  
  addDebugInfo("WiFi已连接! IP: " + WiFi.localIP().toString());
  
  // 设置DNS服务器
  IPAddress dns1(8, 8, 8, 8);
  IPAddress dns2(114, 114, 114, 114);
  WiFi.setDNS(dns1, dns2);
  
  // 配置 NTP 服务器，并强制等待时间同步成功
  configTime(8 * 3600, 0, "pool.ntp.org", "ntp1.aliyun.com", "ntp.ntsc.ac.cn");
  time_t now = time(nullptr);
  // 如果时间戳小于 2020 年，说明还没同步成功
  int ntp_retry = 0;
  int max_retries = 90; // 增加到45秒，提高同步成功率
  while (now < 1577836800 && ntp_retry < max_retries) { 
    delay(500);
    now = time(nullptr);
    ntp_retry++;
    
    // 每10次重试检查一次网络连接
    if (ntp_retry % 10 == 0) {
      if (WiFi.status() != WL_CONNECTED) {
        WiFi.reconnect();
        delay(2000);
      }
    }
  }
  if (now < 1577836800) {
    addDebugInfo("NTP同步失败，使用默认时间");
    // 设置一个合理的默认时间（2026年）
    struct tm timeinfo;
    timeinfo.tm_year = 2026 - 1900;
    timeinfo.tm_mon = 2 - 1;
    timeinfo.tm_mday = 26;
    timeinfo.tm_hour = 8;
    timeinfo.tm_min = 0;
    timeinfo.tm_sec = 0;
    timeinfo.tm_isdst = 0;
    mktime(&timeinfo);
  } else {
    addDebugInfo("NTP时间同步成功");
  }
}

void init_camera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM; config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM; config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM; config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  
  if(psramFound()){
    config.frame_size = FRAMESIZE_SVGA; config.jpeg_quality = 8; config.fb_count = 2; config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_VGA; config.jpeg_quality = 10; config.fb_count = 1;
  }
  
  if (esp_camera_init(&config) != ESP_OK) { cameraInitialized = false; } 
  else { cameraInitialized = true; }
}

void init_sdcard() {
  SD_MMC.setPins(SD_MMC_CLK, SD_MMC_CMD, SD_MMC_D0);
  if (!SD_MMC.begin("/sdcard", true)) {
     if(!SD_MMC.begin("/sdcard", false)) sdCardMounted = false;
     else sdCardMounted = true;
  } else { sdCardMounted = true; }
}

String generate_timestamp_filename(const char* ext) {
  time_t now = time(nullptr);
  struct tm timeinfo;
  localtime_r(&now, &timeinfo);
  char filename[32];
  strftime(filename, sizeof(filename), "%Y%m%d_%H%M%S", &timeinfo);
  return String(filename) + ext;
}

// 获取符合 OSS 要求的 GMT 时间格式
String get_gmt_time() {
  time_t now = time(nullptr);
  struct tm timeinfo;
  gmtime_r(&now, &timeinfo);
  char buf[64];
  strftime(buf, sizeof(buf), "%a, %d %b %Y %H:%M:%S GMT", &timeinfo);
  return String(buf);
}

// 检查网络连接状态
bool check_network_connection() {
  // 检查WiFi连接
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }
  
  // 检查互联网连接（通过DNS解析）
  IPAddress test_ip;
  if (!WiFi.hostByName("www.baidu.com", test_ip)) {
    return false;
  }
  
  // 检查阿里云OSS域名解析
  IPAddress oss_ip;
  String oss_domain = String(oss_bucket) + "." + String(oss_endpoint);
  if (!WiFi.hostByName(oss_domain.c_str(), oss_ip)) {
    return false;
  }
  
  return true;
}

// 阿里云 OSS 上传函数
String upload_to_aliyun_oss(uint8_t* image_data, size_t image_size) {
  if (image_size < 100) return "";
  
  // 检查网络连接
  if (!check_network_connection()) {
    return "";
  }
  
  String filename = generate_timestamp_filename(".jpg");
  String date_str = get_gmt_time();
  String content_type = "image/jpeg";
  // 构建资源路径 (格式必须是 /bucket/object)
  String resource = "/" + String(oss_bucket) + "/" + filename;
  
  // 拼接需要签名的字符串
  String string_to_sign = "PUT\n\n" + content_type + "\n" + date_str + "\n" + resource;
  
  // 使用 mbedtls 进行 HMAC-SHA1 签名运算
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA1), 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char *)oss_access_secret, strlen(oss_access_secret));
  mbedtls_md_hmac_update(&ctx, (const unsigned char *)string_to_sign.c_str(), string_to_sign.length());
  unsigned char mac[20];
  mbedtls_md_hmac_finish(&ctx, mac);
  mbedtls_md_free(&ctx);
  
  // Base64 编码签名结果
  unsigned char base64_buf[64];
  size_t olen = 0;
  mbedtls_base64_encode(base64_buf, sizeof(base64_buf), &olen, mac, 20);
  // 手动添加结束符
  base64_buf[olen] = '\0';
  String signature = String((char*)base64_buf);
  
  // 组装最终的授权头
  String auth_header = "OSS " + String(oss_access_id) + ":" + signature;
  
  // 预先计算好最终的访问URL（上传成功后直接返回）
  String final_url = "https://" + String(oss_bucket) + "." + String(oss_endpoint) + "/" + filename;
  
  // 尝试上传，最多重试5次
  int max_retries = 5;
  for (int retry = 0; retry < max_retries; retry++) {
    if (retry > 0) {
      // 增加重试间隔，给网络恢复时间
      unsigned long delay_time = 3000 + retry * 2000; // 3s, 5s, 7s, 9s, 11s
      delay(delay_time);
      
      // 重试前再次检查网络
      if (!check_network_connection()) {
        continue;
      }
      
      // 重新获取时间，确保签名有效
      date_str = get_gmt_time();
      string_to_sign = "PUT\n\n" + content_type + "\n" + date_str + "\n" + resource;
      
      // 重新计算签名
      mbedtls_md_init(&ctx);
      mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA1), 1);
      mbedtls_md_hmac_starts(&ctx, (const unsigned char *)oss_access_secret, strlen(oss_access_secret));
      mbedtls_md_hmac_update(&ctx, (const unsigned char *)string_to_sign.c_str(), string_to_sign.length());
      mbedtls_md_hmac_finish(&ctx, mac);
      mbedtls_md_free(&ctx);
      
      mbedtls_base64_encode(base64_buf, sizeof(base64_buf), &olen, mac, 20);
      base64_buf[olen] = '\0';
      signature = String((char*)base64_buf);
      auth_header = "OSS " + String(oss_access_id) + ":" + signature;
    }
    
    // 使用 WiFiClientSecure 支持 HTTPS，跳过证书验证
    WiFiClientSecure wifi_client;
    wifi_client.setInsecure(); // 跳过证书验证（生产环境建议使用证书）
    wifi_client.setTimeout(30000); // 增加客户端超时到30秒
    
    HTTPClient http;
    
    // 增加超时防止卡死
    http.setTimeout(30000); // 30秒超时
    http.setConnectTimeout(15000); // 15秒连接超时
    http.setReuse(false); // 每次请求创建新连接
    
    if (!http.begin(wifi_client, final_url)) {
      continue;
    }
    
    http.addHeader("Date", date_str);
    http.addHeader("Content-Type", content_type);
    http.addHeader("Authorization", auth_header);
    http.addHeader("Content-Length", String(image_size));
    http.addHeader("Connection", "close"); // 确保连接关闭
    
    // 发送二进制流
    int httpCode = http.sendRequest("PUT", image_data, image_size);
    
    if (httpCode == 200) { 
      http.end();
      wifi_client.stop();
      return final_url;
    } else {
      if (httpCode == 403 || httpCode == 400) {
        // 403或400错误通常不需要重试
        break;
      }
    }
    
    http.end();
    wifi_client.stop();
    
    // 重试前短暂延迟，让系统有时间恢复
    delay(500);
  }
  
  return "";
}

// 上传任务重写：处理复制好的内存，不堵塞摄像头
void upload_task(void *pvParameters) {
  // 增加上传任务的优先级
  vTaskPrioritySet(NULL, tskIDLE_PRIORITY + 3);
  
  PhotoTaskParams *params = (PhotoTaskParams *)pvParameters;
  if (!params || !params->img_buf) { 
    if (params) free(params);
    isUploading = false; 
    digitalWrite(LED_PIN, LOW);
    vTaskDelete(NULL); 
    return; 
  }
  
  uint8_t *img_buf = params->img_buf;
  size_t img_len = params->img_len;
  bool is_vibration = params->is_vibration;
  free(params); // 释放结构体内存，保留图片 buf
  
  time_t now = time(nullptr);
  char filename[32];
  
  // 保存到本地 TF 卡
  if (is_vibration) {
    snprintf(filename, sizeof(filename), "/sdcard/vib_%ld.jpg", now);
  } else {
    snprintf(filename, sizeof(filename), "/sdcard/img_%ld.jpg", now);
  }
  File file = SD_MMC.open(filename, FILE_WRITE);
  if (file) { file.write(img_buf, img_len); file.close(); }

  // 上传前检查网络连接
  if (!check_network_connection()) {
    isUploading = false;
    digitalWrite(LED_PIN, LOW);
    free(img_buf);
    vTaskDelete(NULL);
    return;
  }

  // 上传至 OSS
  String new_url = upload_to_aliyun_oss(img_buf, img_len);
  if (new_url.startsWith("http")) {
    global_img_url = new_url;
  }
  
  free(img_buf); // 最后一定要释放掉这块堆内存
  digitalWrite(LED_PIN, LOW);
  isUploading = false;
  
  vTaskDelete(NULL);
}

// 拍照功能重写：拍照后立即释放摄像头，彻底告别卡顿！
void take_photo(bool is_vibration_triggered = false) {
  if (!cameraInitialized || !sdCardMounted || isUploading) return;
  isUploading = true;
  digitalWrite(LED_PIN, HIGH);
  
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { digitalWrite(LED_PIN, LOW); isUploading = false; return; }
  
  // 【关键修复】：分配一块新内存拷贝图片数据
  uint8_t *temp_buf = (uint8_t *)heap_caps_malloc(fb->len, MALLOC_CAP_SPIRAM);
  if (!temp_buf) {
    // 降级保护：如果 PSRAM 不足，尝试普通内存
    temp_buf = (uint8_t *)malloc(fb->len);
  }
  
  if (temp_buf) {
    memcpy(temp_buf, fb->buf, fb->len);
    
    PhotoTaskParams *params = (PhotoTaskParams *)malloc(sizeof(PhotoTaskParams));
    if (params) {
      params->img_buf = temp_buf;
      params->img_len = fb->len;
      params->is_vibration = is_vibration_triggered;
      
      esp_camera_fb_return(fb); // ✨ 重点：拷贝完立马释放摄像头，后续完全不卡！
      
      xTaskCreate(upload_task, "upload_task", 16384, (void *)params, 1, &uploadTaskHandle);
      return;
    }
    free(temp_buf); // 如果 params 分配失败，回收 temp_buf
  }
  
  esp_camera_fb_return(fb);
  digitalWrite(LED_PIN, LOW);
  isUploading = false;
}

// (其余 MQTT、OTA、过程处理代码完全保持原样)
void mqtt_callback(char* topic, byte* payload, unsigned int length) {
  // 创建单独的任务处理MQTT命令，避免阻塞
  xTaskCreatePinnedToCore([](void *pvParameters) {
    char* message = (char*)pvParameters;
    if (message) {
      if (String(message) == "capture" || String(message) == "take photo") {
        take_photo(false);
      }
      free(message);
    }
    vTaskDelete(NULL);
  }, "mqtt_command_task", 4096, strndup((char*)payload, length), 2, NULL, 0);
}

void reconnect() {
  while (!client.connected()) {
    if (client.connect(mqtt_uid, mqtt_uid, "")) { client.subscribe(mqtt_topic); } 
    else { delay(2000); }
  }
}

FileTransferContext_t file_transfer_ctx = {
    .state = FILE_TRANSFER_IDLE, .file_size = 0, .packet_size = 23, .file_crc16 = 0,
    .file_name = "", .total_packets = 0, .current_packet = 0, .received_size = 0,
    .calculated_crc16 = 0, .last_activity_time = 0
};

String findLatestBinFile() {
    String latest_file = ""; unsigned long latest_time = 0;
    if (!SD_MMC.exists("/bin")) { return ""; }
    File bin_folder = SD_MMC.open("/bin");
    if (!bin_folder || !bin_folder.isDirectory()) { return ""; }
    File file = bin_folder.openNextFile();
    while (file) {
        if (!file.isDirectory()) {
            String file_name = file.name(); unsigned long file_time = file.getLastWrite();
            if (file_time > latest_time) { latest_time = file_time; latest_file = file_name; }
        }
        file = bin_folder.openNextFile();
    }
    bin_folder.close();
    if (latest_file.length() > 0) { return "/bin/" + latest_file; } 
    else { return ""; }
}

uint16_t calcCRC16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

void sendFileToSTM32(String file_path) {
    File file = SD_MMC.open(file_path, FILE_READ);
    if (!file) {
        ota_debug_info = "无法打开文件!";
        addDebugInfo("错误: 无法打开文件!");
        uint8_t error_packet[32];
        memset(error_packet, 0, 32);
        error_packet[0] = PROTOCOL_HEAD; 
        error_packet[1] = PKT_TYPE_FILE_END; 
        error_packet[2] = ACK_NONE;
        error_packet[30] = 0;
        error_packet[31] = PROTOCOL_TAIL;
        Serial.write(error_packet, 32);
        isFileTransferring = false;
        return;
    }
    
    uint32_t file_size = file.size();
    ota_debug_info = "文件大小: " + String(file_size) + " bytes";
    addDebugInfo("文件大小: " + String(file_size) + " bytes (" + String(file_size/1024) + "KB)");
    
    // 标记正在进行文件传输，防止其他包干扰
    isFileTransferring = true;
    
    uint8_t handshake_packet[32];
    memset(handshake_packet, 0, 32);
    
    // 帧头和类型 - 使用硬编码值
    handshake_packet[0] = 0xA5;
    handshake_packet[1] = 0x03;  // 直接使用0x03，不用宏
    handshake_packet[2] = 0x00;  // ACK_NONE
    
    addDebugInfo("PKT_TYPE_FILE_HANDSHAKE = 0x" + String(PKT_TYPE_FILE_HANDSHAKE, HEX));
    addDebugInfo("写入字节1的值: 0x" + String(handshake_packet[1], HEX));
    
    // file_size (4字节, 小端序)
    handshake_packet[3] = (file_size >> 0) & 0xFF;
    handshake_packet[4] = (file_size >> 8) & 0xFF;
    handshake_packet[5] = (file_size >> 16) & 0xFF;
    handshake_packet[6] = (file_size >> 24) & 0xFF;
    
    // packet_size (2字节, 小端序, 19字节)
    handshake_packet[7] = 19 & 0xFF;  // 低字节
    handshake_packet[8] = (19 >> 8) & 0xFF;  // 高字节
    
    // crc16 (2字节, 小端序)
    handshake_packet[9] = 0;   // 低字节
    handshake_packet[10] = 0;  // 高字节
    
    // file_name (19字节) - 确保填充空格而不是随机值
    int last_slash = file_path.lastIndexOf('/');
    String file_name = file_path.substring(last_slash + 1);
    memset(&handshake_packet[11], 0, 19);  // 先清零
    strncpy((char*)&handshake_packet[11], file_name.c_str(), 18);
    
    // 计算校验和 (从字节3到字节29，共27字节)
    uint8_t checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += handshake_packet[3 + i];
    }
    handshake_packet[30] = checksum;
    handshake_packet[31] = PROTOCOL_TAIL;
    
    // 显示完整握手包内容用于调试
    String packetHex = "握手包内容: ";
    for(int i = 0; i < 32; i++) {
        packetHex += String(handshake_packet[i], HEX);
        packetHex += " ";
    }
    addDebugInfo(packetHex);
    
    // 网页调试信息
    char dbg[128];
    sprintf(dbg, "握手包: H=%02X T=%02X FS=%lu PS=%d CS=%02X", 
        handshake_packet[0], handshake_packet[1], 
        file_size, 19, checksum);
    ota_debug_info = dbg;
    addDebugInfo("发送握手包 - 帧头:0x" + String(handshake_packet[0], HEX) + " 类型:0x" + String(handshake_packet[1], HEX) + " 大小:" + String(file_size) + "B");
    
    isFileTransferring = true;
    
    // 完全清空发送和接收缓冲区
    Serial.flush();
    while (Serial.available()) Serial.read();
    while (Serial2.available()) Serial2.read();
    delay(10);
    
    Serial.write(handshake_packet, 32);
    Serial.flush();
    
    // 等待STM32完全接收
    delay(500);
    
    addDebugInfo("握手包已发送，清空缓冲区并等待ACK...");
    
    uint32_t wait_start = millis();
    bool handshake_ok = false;
    static int debug_counter = 0;
    ack_received = false;
    
    while (millis() - wait_start < 5000) {
        // 使用process_uart()处理接收数据（包括ACK包）
        process_uart();
        
        // 检查是否收到了ACK
        if (ack_received) {
            addDebugInfo("收到ACK! 状态: 成功");
            handshake_ok = true;
            addDebugInfo("握手成功!");
            ack_received = false;
            break;
        }
        
        // 每秒输出一次等待信息
        debug_counter++;
        if (debug_counter % 200 == 0) {
            addDebugInfo("等待ACK中...");
        }
        
        delay(5);
    }
    
    if (!handshake_ok) {
        ota_debug_info = "握手超时!";
        addDebugInfo("错误: 握手超时! STM32未响应");
        file.close();
        isFileTransferring = false;
        return;
    }
    
    uint32_t packet_index = 0;
    uint32_t bytes_sent = 0;
    const uint8_t MAX_RETRIES = 3;
    const uint32_t ACK_TIMEOUT = 500;
    
    while (bytes_sent < file_size) {
        uint8_t data_buffer[19];
        memset(data_buffer, 0, 19);
        int bytes_read = file.read(data_buffer, 19);
        if (bytes_read <= 0) break;
        
        bool packet_ok = false;
        uint8_t retries = 0;
        
        while (!packet_ok && retries < MAX_RETRIES) {
            uint8_t data_packet[32];
            memset(data_packet, 0, 32);
            data_packet[0] = PROTOCOL_HEAD;
            data_packet[1] = PKT_TYPE_FILE_DATA;
            data_packet[2] = ACK_NONE;
            
            data_packet[3] = (packet_index >> 0) & 0xFF;
            data_packet[4] = (packet_index >> 8) & 0xFF;
            data_packet[5] = (packet_index >> 16) & 0xFF;
            data_packet[6] = (packet_index >> 24) & 0xFF;
            
            data_packet[7] = bytes_read & 0xFF;
            data_packet[8] = (bytes_read >> 8) & 0xFF;
            
            memcpy(&data_packet[9], data_buffer, bytes_read);
            
            uint16_t crc = calcCRC16(data_buffer, bytes_read);
            data_packet[28] = crc & 0xFF;
            data_packet[29] = (crc >> 8) & 0xFF;
            
            checksum = 0;
            for (int i = 0; i < 27; i++) {
                checksum += data_packet[3 + i];
            }
            data_packet[30] = checksum;
            data_packet[31] = PROTOCOL_TAIL;
            
            Serial.write(data_packet, 32);
            Serial.flush();
            
            if (packet_index % 50 == 0) {
                addDebugInfo("发送数据包#" + String(packet_index) + " 大小:" + String(bytes_read) + "B");
            }
            
            uint32_t ack_start = millis();
            bool got_ack = false;
            ack_received = false;
            
            while (millis() - ack_start < ACK_TIMEOUT) {
                // 使用process_uart()处理接收数据
                process_uart();
                
                if (ack_received) {
                    // 检查ACK的包索引
                    got_ack = true;
                    ack_received = false;
                    
                    // 因为process_uart()已经处理了ACK，我们假设索引匹配（简化处理）
                    // 如果需要更精确的检查，可以扩展ack_received变量来保存状态
                    packet_ok = true;
                    break;
                }
                delay(1);
            }
            
            if (!got_ack) {
                ota_debug_info = "包" + String(packet_index) + "超时，重传...";
                addDebugInfo("警告: 包#" + String(packet_index) + " ACK超时，准备重传 (重试" + String(retries+1) + "/3)");
            }
            
            retries++;
        }
        
        if (packet_ok) {
            bytes_sent += bytes_read;
            packet_index++;
            if (packet_index % 100 == 0) {
                ota_debug_info = "已发送: " + String(bytes_sent) + "/" + String(file_size) + " bytes";
                addDebugInfo("传输进度: " + String(bytes_sent*100/file_size) + "% (" + String(bytes_sent) + "/" + String(file_size) + "B)");
            }
        } else {
            ota_debug_info = "包" + String(packet_index) + "重传失败!";
            addDebugInfo("错误: 包#" + String(packet_index) + " 重传失败，传输中止!");
            break;
        }
        
        delayMicroseconds(100);
    }
    
    file.close();
    addDebugInfo("文件数据发送完成，共" + String(packet_index) + "个数据包");
    
    uint8_t end_packet[32];
    memset(end_packet, 0, 32);
    end_packet[0] = PROTOCOL_HEAD;
    end_packet[1] = PKT_TYPE_FILE_END;
    end_packet[2] = ACK_NONE;
    
    end_packet[3] = (packet_index >> 0) & 0xFF;
    end_packet[4] = (packet_index >> 8) & 0xFF;
    end_packet[5] = (packet_index >> 16) & 0xFF;
    end_packet[6] = (packet_index >> 24) & 0xFF;
    
    end_packet[7] = (bytes_sent >> 0) & 0xFF;
    end_packet[8] = (bytes_sent >> 8) & 0xFF;
    end_packet[9] = (bytes_sent >> 16) & 0xFF;
    end_packet[10] = (bytes_sent >> 24) & 0xFF;
    
    end_packet[11] = 0;
    end_packet[12] = 0;
    end_packet[13] = 0;
    
    checksum = 0;
    for (int i = 0; i < 27; i++) {
        checksum += end_packet[3 + i];
    }
    end_packet[30] = checksum;
    end_packet[31] = PROTOCOL_TAIL;
    
    addDebugInfo("发送传输结束包...");
    Serial.write(end_packet, 32);
    
    isFileTransferring = false;
    ota_debug_info = "传输完成!";
    addDebugInfo("========== OTA传输完成 ==========");
    addDebugInfo("传输完成! 共发送 " + String(bytes_sent) + " 字节");
}

void handleOTARequest() {
    addDebugInfo("========== OTA传输开始 ==========");
    ota_debug_info = "正在查找bin文件...";
    addDebugInfo("正在查找bin文件...");
    String latest_file = findLatestBinFile();
    ota_debug_info = "找到文件: " + latest_file;
    addDebugInfo("找到文件: " + latest_file);
    if (latest_file.length() > 0) { 
        ota_debug_info = "开始发送: " + latest_file;
        addDebugInfo("开始发送: " + latest_file);
        sendFileToSTM32(latest_file); 
    } 
    else {
        ota_debug_info = "未找到bin文件!";
        addDebugInfo("错误: 未找到bin文件!");
        uint8_t error_packet[32];
        memset(error_packet, 0, 32);
        error_packet[0] = PROTOCOL_HEAD;
        error_packet[1] = PKT_TYPE_FILE_END;
        error_packet[2] = ACK_NONE;
        error_packet[30] = 0;
        error_packet[31] = PROTOCOL_TAIL;
        Serial.write(error_packet, 32);
    }
}

void process_uart() {
    if (state == WAIT_BODY && (millis() - last_byte_time > 20)) { state = WAIT_HEAD; rx_idx = 0; }
    int available = Serial2.available();
    if (available > 0) {
        int max_read = 64; 
        while (Serial2.available() && max_read--) {
            uint8_t byte = Serial2.read(); last_byte_time = millis();
            switch (state) {
                case WAIT_HEAD:
                    if (byte == PROTOCOL_HEAD) { rx_buf[0] = byte; rx_idx = 1; state = WAIT_BODY; }
                    break;
                case WAIT_BODY:
                    rx_buf[rx_idx++] = byte;
                    if (rx_idx >= UART_PACKET_LEN) {
                        UART_Packet_t* pkt = (UART_Packet_t*)rx_buf;
                        if (rx_buf[0] == PROTOCOL_HEAD && rx_buf[31] == PROTOCOL_TAIL) {
                            // 优先处理文件ACK包（无论是否在传输中）
                            if (rx_buf[1] == PKT_TYPE_FILE_ACK) {
                                UART_Packet_t* pkt = (UART_Packet_t*)rx_buf;
                                last_ack_packet_index = pkt->data.file_ack.packet_index; ack_received = true;
                            }
                            // 只有不在文件传输中时才处理其他类型的包
                            else if (!isFileTransferring) {
                                if (rx_buf[1] == PKT_TYPE_SENSOR) {
                                    latest_sensor.temp = rx_buf[3]; latest_sensor.humi = rx_buf[4];
                                    latest_sensor.light_val = rx_buf[5] | (rx_buf[6] << 8);
                                    latest_sensor.sensor_flags = rx_buf[7];
                                    memcpy(&latest_sensor.gps_lat, &rx_buf[8], 4); memcpy(&latest_sensor.gps_lon, &rx_buf[12], 4);
                                    latest_rx_time = millis();
                                    bool is_vibrating = (latest_sensor.sensor_flags & 0x02) ? true : false;
                                    static bool last_vibrate_state = false;
                                    if (is_vibrating && !last_vibrate_state) { 
                                        addDebugInfo("检测到振动! 触发拍照");
                                        take_photo(true); 
                                    }
                                    last_vibrate_state = is_vibrating;
                                }
                                else if (rx_buf[1] == PKT_TYPE_CMD) {
                                    uint8_t cmd_id = rx_buf[5];
                                    if (cmd_id == 99) {
                                        isFileTransferring = true;
                                        state = WAIT_HEAD; rx_idx = 0;
                                        handleOTARequest();
                                        return;
                                    }
                                    else if (cmd_id == 200) {
                                        // 时间同步请求 - 获取NTP时间并返回
                                        uint32_t ntp_time = 0;
                                        if (WiFi.status() == WL_CONNECTED) {
                                            // 强制同步NTP时间
                                            configTime(8 * 3600, 0, "pool.ntp.org", "time.nist.gov");
                                            struct tm timeinfo;
                                            if (getLocalTime(&timeinfo)) {
                                                ntp_time = mktime(&timeinfo);
                                                Serial.printf("[TimeSync] NTP time: %lu\r\n", ntp_time);
                                                
                                                // 返回时间给STM32 (使用cmd_id=100表示响应)
                                                uint8_t wifi_status = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
                                                uint8_t sd_status = sdCardMounted ? 1 : 0;
                                                sendControlCommand(wifi_status, sd_status, 100);
                                                Serial.println("[TimeSync] Time response sent to STM32");
                                            } else {
                                                Serial.println("[TimeSync] Failed to get local time");
                                            }
                                        } else {
                                            Serial.println("[TimeSync] WiFi not connected, cannot get NTP time");
                                        }
                                        state = WAIT_HEAD; rx_idx = 0;
                                        return;
                                    }
                                }
                                else if (rx_buf[1] == PKT_TYPE_FILE_HANDSHAKE) {
                                    UART_Packet_t* pkt = (UART_Packet_t*)rx_buf;
                                    if (strcmp(pkt->data.file_handshake.file_name, "OTA_UPDATE") == 0) {
                                        isFileTransferring = true;
                                        state = WAIT_HEAD; rx_idx = 0;
                                        handleOTARequest();
                                        return;
                                    }
                                }
                            }
                        }
                        state = WAIT_HEAD; rx_idx = 0;
                    }
                    break;
            }
        }
    }
}

// 发送控制指令到STM32
void sendControlCommand(uint8_t wifi_status, uint8_t sd_status, uint8_t cmd_id) {
  // 如果正在进行文件传输，跳过其他传输
  if (isFileTransferring) {
    return;
  }
  
  uint8_t cmd_packet[32];
  memset(cmd_packet, 0, 32);
  cmd_packet[0] = PROTOCOL_HEAD;
  cmd_packet[1] = PKT_TYPE_CMD;
  cmd_packet[2] = ACK_NONE;
  
  // 填充控制指令数据
  cmd_packet[3] = wifi_status;
  cmd_packet[4] = sd_status;
  cmd_packet[5] = cmd_id;
  
  // server_time (4字节)
  uint32_t t = time(nullptr);
  cmd_packet[6] = (t >> 0) & 0xFF;
  cmd_packet[7] = (t >> 8) & 0xFF;
  cmd_packet[8] = (t >> 16) & 0xFF;
  cmd_packet[9] = (t >> 24) & 0xFF;
  
  // 计算校验和
  uint8_t checksum = 0;
  for (int i = 0; i < 27; i++) {
    checksum += cmd_packet[3 + i];
  }
  cmd_packet[30] = checksum;
  cmd_packet[31] = PROTOCOL_TAIL;
  
  Serial.write(cmd_packet, 32);
}

// 定期发送状态更新
void sendStatusUpdate() {
  // 如果正在进行文件传输，跳过状态更新
  if (isFileTransferring) {
    return;
  }
  
  uint8_t wifi_status = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  uint8_t sd_status = sdCardMounted ? 1 : 0;
  sendControlCommand(wifi_status, sd_status, 0); // cmd_id=0表示状态更新
}

// 发送存活信号到STM32
void sendHeartbeat() {
  // 如果正在进行文件传输，跳过心跳信号
  if (isFileTransferring) {
    return;
  }
  
  uint8_t wifi_status = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  uint8_t sd_status = sdCardMounted ? 1 : 0;
  sendControlCommand(wifi_status, sd_status, 99); // cmd_id=99表示存活信号
}

// ================= YMODEM 协议实现 =================

/**
 * 计算CRC16校验值
 * @param data: 数据指针
 * @param length: 数据长度
 * @return: CRC16校验值
 */
uint16_t YMODEM_CalcCRC16(const uint8_t* data, uint16_t length) {
  uint16_t crc = 0x0000;
  while (length--) {
    crc ^= (*data++) << 8;
    for (int i = 0; i < 8; i++) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

/**
 * 发送YMODEM数据包
 * @param packet: 数据包指针
 * @param packet_size: 数据包大小
 * @return: 是否发送成功
 */
bool YMODEM_SendPacket(const uint8_t* packet, uint16_t packet_size) {
  size_t bytes_written = Serial.write(packet, packet_size);
  return (bytes_written == packet_size);
}

/**
 * 等待接收方的响应
 * @param timeout_ms: 超时时间（毫秒）
 * @return: 接收到的响应字符
 */
uint8_t YMODEM_WaitForResponse(uint32_t timeout_ms) {
  unsigned long start_time = millis();
  while (millis() - start_time < timeout_ms) {
    if (Serial2.available()) {
      return Serial2.read();
    }
    delay(1);
  }
  return 0; // 超时
}

/**
 * 使用YMODEM协议发送文件
 * @param file_path: 文件路径
 * @return: 是否发送成功
 */
bool YMODEM_SendFile(String file_path) {
  File file = SD_MMC.open(file_path, FILE_READ);
  if (!file) {
    return false;
  }
  
  ymodem_context.state = YMODEM_STATE_WAIT_C;
  ymodem_context.current_packet = 0;
  ymodem_context.file_size = file.size();
  ymodem_context.bytes_sent = 0;
  ymodem_context.last_activity_time = millis();
  
  bool success = false;
  int retry_count = 0;
  const int max_retries = 10;
  
  while (ymodem_context.state != YMODEM_STATE_FINISH && ymodem_context.state != YMODEM_STATE_ERROR) {
    switch (ymodem_context.state) {
      case YMODEM_STATE_WAIT_C:
        {
          uint8_t response = YMODEM_WaitForResponse(5000);
          if (response == YMODEM_C) {
            ymodem_context.state = YMODEM_STATE_SEND_FILE_INFO;
            retry_count = 0;
          } else if (response == YMODEM_CAN) {
            ymodem_context.state = YMODEM_STATE_ERROR;
          } else {
            retry_count++;
            if (retry_count >= max_retries) {
              ymodem_context.state = YMODEM_STATE_ERROR;
            }
          }
        }
        break;
        
      case YMODEM_STATE_SEND_FILE_INFO:
        {
          YMODEM_Packet_t packet;
          packet.type = YMODEM_STX;
          packet.packet_num = 0;
          packet.packet_num_complement = 0xFF;
          
          int last_slash = file_path.lastIndexOf('/');
          String file_name = file_path.substring(last_slash + 1);
          strncpy(packet.payload.file_info.file_name, file_name.c_str(), sizeof(packet.payload.file_info.file_name) - 1);
          packet.payload.file_info.file_name[sizeof(packet.payload.file_info.file_name) - 1] = '\0';
          
          snprintf(packet.payload.file_info.file_size, sizeof(packet.payload.file_info.file_size), "%lu", ymodem_context.file_size);
          
          memset(packet.payload.file_info.padding, 0, sizeof(packet.payload.file_info.padding));
          
          packet.crc = YMODEM_CalcCRC16((uint8_t*)&packet.payload, YMODEM_PACKET_SIZE_1024);
          
          if (YMODEM_SendPacket((uint8_t*)&packet, YMODEM_PACKET_1024_TOTAL_SIZE)) {
            ymodem_context.current_packet = 1;
            ymodem_context.state = YMODEM_STATE_WAIT_ACK;
            retry_count = 0;
          } else {
            ymodem_context.state = YMODEM_STATE_ERROR;
          }
        }
        break;
        
      case YMODEM_STATE_SEND_DATA:
        {
          YMODEM_Packet_t packet;
          packet.type = ymodem_context.use_1024_packets ? YMODEM_STX : YMODEM_SOH;
          packet.packet_num = ymodem_context.current_packet;
          packet.packet_num_complement = 0xFF - packet.packet_num;
          
          uint16_t packet_size = ymodem_context.use_1024_packets ? YMODEM_PACKET_SIZE_1024 : YMODEM_PACKET_SIZE_128;
          uint16_t bytes_read = file.read(ymodem_context.use_1024_packets ? packet.payload.data_1024 : packet.payload.data_128, packet_size);
          
          if (bytes_read < packet_size) {
            memset(ymodem_context.use_1024_packets ? &packet.payload.data_1024[bytes_read] : &packet.payload.data_128[bytes_read], 0x1A, packet_size - bytes_read);
          }
          
          packet.crc = YMODEM_CalcCRC16((uint8_t*)(ymodem_context.use_1024_packets ? packet.payload.data_1024 : packet.payload.data_128), packet_size);
          
          if (YMODEM_SendPacket((uint8_t*)&packet, ymodem_context.use_1024_packets ? YMODEM_PACKET_1024_TOTAL_SIZE : YMODEM_PACKET_128_TOTAL_SIZE)) {
            ymodem_context.bytes_sent += bytes_read;
            ymodem_context.current_packet++;
            ymodem_context.state = YMODEM_STATE_WAIT_ACK;
            retry_count = 0;
          } else {
            ymodem_context.state = YMODEM_STATE_ERROR;
          }
        }
        break;
        
      case YMODEM_STATE_WAIT_ACK:
        {
          uint8_t response = YMODEM_WaitForResponse(3000);
          if (response == YMODEM_ACK) {
            if (ymodem_context.bytes_sent >= ymodem_context.file_size && ymodem_context.bytes_sent > 0) {
              ymodem_context.state = YMODEM_STATE_SEND_EOT;
            } else {
              ymodem_context.state = YMODEM_STATE_SEND_DATA;
            }
            retry_count = 0;
          } else if (response == YMODEM_NAK) {
            retry_count++;
            if (retry_count >= max_retries) {
              ymodem_context.state = YMODEM_STATE_ERROR;
            } else {
              ymodem_context.state = YMODEM_STATE_SEND_FILE_INFO;
            }
          } else if (response == YMODEM_C) {
            ymodem_context.state = YMODEM_STATE_SEND_FILE_INFO;
            ymodem_context.current_packet = 0;
            retry_count = 0;
          } else if (response == YMODEM_CAN) {
            ymodem_context.state = YMODEM_STATE_ERROR;
          } else {
            retry_count++;
            if (retry_count >= max_retries) {
              ymodem_context.state = YMODEM_STATE_ERROR;
            }
          }
        }
        break;
        
      case YMODEM_STATE_SEND_EOT:
        Serial.write(YMODEM_EOT);
        ymodem_context.state = YMODEM_STATE_WAIT_ACK;
        retry_count = 0;
        break;
        
      default:
        break;
    }
  }
  
  if (ymodem_context.state == YMODEM_STATE_SEND_EOT) {
    uint8_t response = YMODEM_WaitForResponse(3000);
    if (response == YMODEM_NAK) {
      Serial.write(YMODEM_EOT);
      response = YMODEM_WaitForResponse(3000);
    }
    if (response == YMODEM_ACK) {
      uint8_t c_response = YMODEM_WaitForResponse(3000);
      if (c_response == YMODEM_C) {
        YMODEM_Packet_t end_packet;
        end_packet.type = YMODEM_STX;
        end_packet.packet_num = 0;
        end_packet.packet_num_complement = 0xFF;
        memset(&end_packet.payload, 0, sizeof(end_packet.payload));
        end_packet.crc = YMODEM_CalcCRC16((uint8_t*)&end_packet.payload, YMODEM_PACKET_SIZE_1024);
        YMODEM_SendPacket((uint8_t*)&end_packet, YMODEM_PACKET_1024_TOTAL_SIZE);
        response = YMODEM_WaitForResponse(3000);
        if (response == YMODEM_ACK) {
          success = true;
        }
      }
    }
  }
  
  file.close();
  ymodem_context.state = YMODEM_STATE_IDLE;
  
  return success;
}

void setup() {
  // 初始化串口
  // 串口0（Serial）：用于发送数据到STM32，波特率设置为921600（与UART_BAUD定义一致）
  Serial.begin(UART_BAUD);
  // 给串口初始化时间
  delay(100);
  
  // 串口2（Serial2）：用于接收STM32信息，仅使用RX引脚（41），波特率设置为921600（与UART_BAUD定义一致）
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, -1); // -1表示不使用TX引脚
  
  addDebugInfo("系统启动中...");
  
  init_camera();
  init_sdcard();
  
  setup_wifi();
  startCameraServer();
  
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(mqtt_callback);
  client.setKeepAlive(60);
  
  pinMode(LED_PIN, OUTPUT);
  
  addDebugInfo("系统初始化完成!");
  addDebugInfo("WiFi: " + String(ssid));
  addDebugInfo("MQTT主题: " + String(mqtt_topic));
}

void loop() {
  if (isRecording) {
    digitalWrite(LED_PIN, HIGH); 
    if (!videoFile) {
      String fileName;
      if (strlen(recFileName) > 0) fileName = "/video/" + String(recFileName) + ".mjpeg";
      else fileName = "/video/DVR_" + String(millis()) + ".mjpeg";
      if(!SD_MMC.exists("/video")) SD_MMC.mkdir("/video");
      videoFile = SD_MMC.open(fileName.c_str(), FILE_WRITE);
    }
    unsigned long now = millis();
    if (now > recordEndTime) {
      addDebugInfo("录像完成!");
      isRecording = false;
    }
    else {
      camera_fb_t *fb = esp_camera_fb_get();
      if (fb) {
        if(videoFile) videoFile.write(fb->buf, fb->len);
        esp_camera_fb_return(fb);
      }
    }
  } else {
    digitalWrite(LED_PIN, LOW);
    if (videoFile) { videoFile.close(); videoFile = File(); }
  }

  if (!client.connected()) reconnect();
  client.loop();
  process_uart();

  // 定期发送存活信号到STM32（每3秒）
  static uint32_t last_heartbeat = 0;
  if (millis() - last_heartbeat > 3000) { // 每3秒发送一次
    last_heartbeat = millis();
    sendHeartbeat();
  }
  
  // 定期发送状态更新到STM32
  static uint32_t last_status_update = 0;
  if (millis() - last_status_update > 10000) { // 每10秒发送一次
    last_status_update = millis();
    sendStatusUpdate();
  }

  // 定期检查NTP同步状态
  static uint32_t last_ntp_check = 0;
  if (millis() - last_ntp_check > 30000) { // 每30秒检查一次
    last_ntp_check = millis();
    time_t now = time(nullptr);
    if (now < 1577836800) {
      // 重新配置NTP服务器
      configTime(8 * 3600, 0, "pool.ntp.org", "ntp1.aliyun.com", "ntp.ntsc.ac.cn");
      // 等待2秒让NTP客户端有时间同步
      delay(2000);
    }
  }

  static uint32_t last_pub = 0;
  if (millis() - last_pub > 5000) {
    last_pub = millis();
    
    if (millis() - latest_rx_time < 5000) {
        String msg = "{";
        msg += "\"temp\":" + String(latest_sensor.temp) + ",";
        msg += "\"humi\":" + String(latest_sensor.humi) + ",";
        msg += "\"light\":" + String(latest_sensor.light_val) + ",";
        msg += "\"vibrate\":" + String((latest_sensor.sensor_flags & 0x02) ? 1 : 0) + ",";
        msg += "\"human\":" + String((latest_sensor.sensor_flags & 0x01) ? 1 : 0) + ",";
        msg += "\"hall\":" + String((latest_sensor.sensor_flags & 0x04) ? 1 : 0) + ",";
        msg += "\"gps_lat\":" + String(latest_sensor.gps_lat) + ",";
        msg += "\"gps_lon\":" + String(latest_sensor.gps_lon) + ",";
        msg += "\"imag\":\"" + global_img_url + "\",";
        msg += "\"url\":\"http://" + WiFi.localIP().toString() + "\"";
        msg += "}";
        
        client.publish(mqtt_topic, msg.c_str());
        
        static int pub_count = 0;
        pub_count++;
        if (pub_count >= 6) {
            pub_count = 0;
            addDebugInfo("MQTT发送成功 - 温度:" + String(latest_sensor.temp) + "°C, 湿度:" + String(latest_sensor.humi) + "%, 光照:" + String(latest_sensor.light_val));
        }
    } else {
        static int timeout_count = 0;
        timeout_count++;
        if (timeout_count >= 6) {
            timeout_count = 0;
            addDebugInfo("警告: STM32数据接收超时!");
        }
    }
  }
}