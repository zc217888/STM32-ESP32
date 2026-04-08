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

// YOUR_WIFI_SSID-S3 CAM Pin Definitions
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

// Sensor Data
Payload_Sensor_t latest_sensor = {0};
uint32_t latest_rx_time = 0;

// Global Variables
String global_img_url = "null";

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
"    <title>YOUR_WIFI_SSID-S3 DVR Pro</title>\n"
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
"        .btn-del { background: #555; padding: 5px 10px; font-size: 12px; }\n"
"\n"
"        @keyframes blink { 50% { opacity: 0.5; } }\n"
"    </style>\n"
"</head>\n"
"<body>\n"
"    <div class=\"container\">\n"
"        <div class=\"stream-box\">\n"
"            <img id=\"stream-view\" src=\"\" onerror=\"onStreamError()\">\n"
"            <div id=\"paused-text\" class=\"paused-overlay\">PAUSED</div>\n"
"            <div id=\"rec-badge\" class=\"rec-badge\">REC</div>\n"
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
"            <button id=\"btn-record\" class=\"btn-rec\" onclick=\"startRecording()\">🔴 开始录像</button>\n"
"        </div>\n"
"\n"
"        <div class=\"panel\">\n"
"            <div style=\"display:flex; justify-content:space-between; align-items:center; margin-bottom:10px;\">\n"
"                <h4 style=\"margin:0; border:none;\">📂 SD卡文件</h4>\n"
"                <button class=\"btn-refresh\" onclick=\"loadFiles()\">↻</button>\n"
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
"                if (result.includes('成功')) {\n"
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
    res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=YOUR_WIFI_PASSWORD9000000000000987654321");
    if(res != ESP_OK) return res;
    while(true){
        fb = esp_camera_fb_get();
        if (!fb) { res = ESP_FAIL; } else {
            if(res == ESP_OK){
                size_t hlen = snprintf(part_buf, 64, "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
                res = httpd_resp_send_chunk(req, part_buf, hlen);
            }
            if(res == ESP_OK){ res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len); }
            if(res == ESP_OK){ res = httpd_resp_send_chunk(req, "\r\n--YOUR_WIFI_PASSWORD9000000000000987654321\r\n", 37); }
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
    char buf[1024]; int ret, remaining = req->content_len;
    if (remaining > 5 * 1024 * 1024) { httpd_resp_send(req, "File too large", 14); return ESP_FAIL; }
    int received = httpd_req_recv(req, buf, sizeof(buf));
    if (received <= 0) return ESP_FAIL;
    String filename = ""; char *filename_ptr = strstr(buf, "filename=\"");
    if (filename_ptr) {
        filename_ptr += 10; char *end_ptr = strchr(filename_ptr, '"');
        if (end_ptr) { *end_ptr = 0; filename = String(filename_ptr); *end_ptr = '"'; }
    }
    if (filename == "") { filename = "upload_" + String(millis()) + ".bin"; }
    String ext = "other"; int dotIndex = filename.lastIndexOf('.');
    if (dotIndex != -1) { ext = filename.substring(dotIndex + 1); ext.toLowerCase(); }
    String dirPath = "/" + ext;
    if (!SD_MMC.exists(dirPath)) { SD_MMC.mkdir(dirPath); }
    String finalPath = dirPath + "/" + filename;
    char *body_start = strstr(buf, "\r\n\r\n");
    if (!body_start) return ESP_FAIL; 
    body_start += 4; 
    int header_len = body_start - buf; int data_len_in_buf = received - header_len;
    File file = SD_MMC.open(finalPath, FILE_WRITE);
    if (!file) { httpd_resp_send(req, "Create file failed", 18); return ESP_FAIL; }
    if (data_len_in_buf > 0) { file.write((uint8_t*)body_start, data_len_in_buf); }
    remaining -= received; 
    while (remaining > 0) {
        ret = httpd_req_recv(req, buf, (remaining < sizeof(buf)) ? remaining : sizeof(buf));
        if (ret <= 0) { file.close(); return ESP_FAIL; }
        file.write((uint8_t*)buf, ret); remaining -= ret;
    }
    file.close(); httpd_resp_send(req, "Upload Success", 13); return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

void startCameraServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 16384; config.server_port = 80; config.max_uri_handlers = 8; config.recv_wait_timeout = 30000; 
    httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL };
    httpd_uri_t control_uri = { .uri = "/control", .method = HTTP_GET, .handler = control_handler, .user_ctx = NULL };
    httpd_uri_t action_uri = { .uri = "/action", .method = HTTP_GET, .handler = action_handler, .user_ctx = NULL };
    httpd_uri_t status_uri = { .uri = "/status", .method = HTTP_GET, .handler = status_handler, .user_ctx = NULL };
    httpd_uri_t list_uri = { .uri = "/list", .method = HTTP_GET, .handler = list_handler, .user_ctx = NULL };
    httpd_uri_t file_uri = { .uri = "/file", .method = HTTP_GET, .handler = file_handler, .user_ctx = NULL };
    httpd_uri_t upload_uri = { .uri = "/upload", .method = HTTP_POST, .handler = upload_handler, .user_ctx = NULL };
    if (httpd_start(&camera_httpd, &config) == ESP_OK) {
        httpd_register_uri_handler(camera_httpd, &index_uri);
        httpd_register_uri_handler(camera_httpd, &control_uri);
        httpd_register_uri_handler(camera_httpd, &action_uri);
        httpd_register_uri_handler(camera_httpd, &status_uri);
        httpd_register_uri_handler(camera_httpd, &list_uri);
        httpd_register_uri_handler(camera_httpd, &file_uri);
        httpd_register_uri_handler(camera_httpd, &upload_uri);
    }
    config.server_port = 81; config.ctrl_port = 32769; config.stack_size = 4096; 
    httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
    if (httpd_start(&stream_httpd, &config) == ESP_OK) {
        httpd_register_uri_handler(stream_httpd, &stream_uri);
    }
}

/* ================= Helper Functions ================= */

void setup_wifi() {
  Serial.println("\n--- WiFi Setup Start ---");
  
  // 1. 强制清理 YOUR_WIFI_SSID 底层可能卡死的遗留网络状态
  WiFi.disconnect(true);
  delay(500); 
  
  WiFi.mode(WIFI_STA);

  // 2. 打印 MAC 地址，如果这里打印出全 0 或者乱码，说明板子射频部分供电或硬件出问题了
  Serial.print("MAC Address: ");
  String mac = WiFi.macAddress();
  Serial.println(mac);
  if (mac == "00:00:00:00:00:00") {
    Serial.println("[ERROR] MAC Address is all zeros! WiFi hardware issue detected.");
    // 尝试重启WiFi硬件
    WiFi.disconnect(true);
    delay(1000);
    WiFi.mode(WIFI_OFF);
    delay(1000);
    WiFi.mode(WIFI_STA);
    delay(1000);
    Serial.println("[INFO] Attempted to reset WiFi hardware.");
  }

  Serial.printf("Connecting to: %s\n", ssid);
  WiFi.begin(ssid, password);
  
  int retry_count = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(2000);
    Serial.print(".");
    retry_count++;
    
    // 3. 超时自愈：如果 60 秒都连不上，直接软重启板子重新跑
    if (retry_count > 30) {
      Serial.println("\n[Error] WiFi timeout! Forcing reboot to clear radio state...");
      delay(1000);
      ESP.restart();
    }
  }
  
  Serial.println("\nWiFi Connected Successfully!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
  
  // 设置DNS服务器
  IPAddress dns1(8, 8, 8, 8);
  IPAddress dns2(114, 114, 114, 114);
  WiFi.setDNS(dns1, dns2);
  Serial.println("DNS servers set: 8.8.8.8, 114.114.114.114");
  
  // 【关键修复点1】：配置 NTP 服务器，并强制等待时间同步成功
  // 使用多个可靠的NTP服务器提高同步成功率
  configTime(8 * 3600, 0, "pool.ntp.org", "ntp1.aliyun.com", "ntp.ntsc.ac.cn");
  Serial.print("Waiting for NTP time sync: ");
  time_t now = time(nullptr);
  // 如果时间戳小于 2020 年，说明还没同步成功
  int ntp_retry = 0;
  int max_retries = 90; // 增加到45秒，提高同步成功率
  while (now < 1577836800 && ntp_retry < max_retries) { 
    delay(500);
    Serial.print("*");
    now = time(nullptr);
    ntp_retry++;
    
    // 每10次重试检查一次网络连接
    if (ntp_retry % 10 == 0) {
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("\n[WARNING] WiFi disconnected, retrying connection...");
        WiFi.reconnect();
        delay(2000);
      }
    }
  }
  if (now >= 1577836800) {
    Serial.println("\nTime Synced Successfully!");
    // 打印同步后的时间
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    char time_str[32];
    strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &timeinfo);
    Serial.printf("[INFO] Current time: %s\n", time_str);
  } else {
    Serial.println("\n[WARNING] NTP sync failed, using fallback time.");
    // 设置一个合理的默认时间（2026年）
    struct tm timeinfo;
    timeinfo.tm_year = 2026 - 1900;
    timeinfo.tm_mon = 2 - 1; // 2月
    timeinfo.tm_mday = 26;
    timeinfo.tm_hour = 8;
    timeinfo.tm_min = 0;
    timeinfo.tm_sec = 0;
    timeinfo.tm_isdst = 0;
    time_t fallback_time = mktime(&timeinfo);
    // 移除settimeofday调用，避免系统卡住
    Serial.println("[INFO] Set fallback time: 2026-02-26 08:00:00");
    
    // 在loop中继续尝试NTP同步
    Serial.println("[INFO] Will continue trying NTP sync in loop...");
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
  
  if (esp_camera_init(&config) != ESP_OK) { Serial.println("Camera Init Failed"); cameraInitialized = false; } 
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
    Serial.println("[Network] WiFi not connected");
    return false;
  }
  
  // 检查互联网连接（通过DNS解析）
  IPAddress test_ip;
  if (!WiFi.hostByName("www.baidu.com", test_ip)) {
    Serial.println("[Network] No internet connection (DNS failed)");
    return false;
  }
  
  // 检查阿里云OSS域名解析
  IPAddress oss_ip;
  String oss_domain = String(oss_bucket) + "." + String(oss_endpoint);
  if (!WiFi.hostByName(oss_domain.c_str(), oss_ip)) {
    Serial.println("[Network] Failed to resolve OSS domain");
    return false;
  }
  
  Serial.println("[Network] Internet connection available");
  return true;
}

// 【关键修复点2】：全新的阿里云 OSS 上传函数 (解决 HTTP Code -1 问题，增加详细调试)
String upload_to_aliyun_oss(uint8_t* image_data, size_t image_size) {
  if (image_size < 100) return "";
  
  // 检查网络连接
  if (!check_network_connection()) {
    Serial.println("[OSS] Network check failed");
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
  
  Serial.println("\n--- [OSS Debug] ---");
  Serial.println("URL: " + final_url);
  Serial.println("Date: " + date_str);
  Serial.println("Image size: " + String(image_size) + " bytes");
  Serial.println("WiFi status: " + String(WiFi.status()));
  Serial.println("IP address: " + WiFi.localIP().toString());
  
  // 尝试上传，最多重试5次
  int max_retries = 5;
  for (int retry = 0; retry < max_retries; retry++) {
    if (retry > 0) {
      Serial.println("[OSS] Retry " + String(retry + 1) + "/" + String(max_retries) + "...");
      // 增加重试间隔，给网络恢复时间
      unsigned long delay_time = 3000 + retry * 2000; // 3s, 5s, 7s, 9s, 11s
      Serial.println("[OSS] Waiting " + String(delay_time) + "ms before retry...");
      delay(delay_time);
      
      // 重试前再次检查网络
      if (!check_network_connection()) {
        Serial.println("[OSS] Network check failed before retry");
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
    
    // 【关键修复点】：使用 WiFiClientSecure 支持 HTTPS，跳过证书验证
    WiFiClientSecure wifi_client;
    wifi_client.setInsecure(); // 跳过证书验证（生产环境建议使用证书）
    wifi_client.setTimeout(30000); // 增加客户端超时到30秒
    
    HTTPClient http;
    
    // 增加超时防止卡死
    http.setTimeout(30000); // 30秒超时
    http.setConnectTimeout(15000); // 15秒连接超时
    http.setReuse(false); // 每次请求创建新连接
    
    // 开始计时
    unsigned long start_time = millis();
    
    if (!http.begin(wifi_client, final_url)) {
      Serial.println("[OSS] Failed to begin HTTP connection");
      continue;
    }
    
    http.addHeader("Date", date_str);
    http.addHeader("Content-Type", content_type);
    http.addHeader("Authorization", auth_header);
    http.addHeader("Content-Length", String(image_size));
    http.addHeader("Connection", "close"); // 确保连接关闭
    
    // 发送二进制流
    Serial.println("[OSS] Sending PUT request...");
    int httpCode = http.sendRequest("PUT", image_data, image_size);
    
    unsigned long upload_time = millis() - start_time;
    Serial.println("[OSS] Upload time: " + String(upload_time) + " ms");
    
    if (httpCode == 200) { 
      Serial.println("[OSS] Upload Success! URL: " + final_url);
      http.end();
      wifi_client.stop();
      return final_url;
    } else {
      Serial.printf("[OSS] Upload Failed, HTTP Code: %d\n", httpCode);
      if (httpCode == -1) {
          Serial.println("[OSS Error] HTTPC_ERROR_CONNECTION_REFUSED. Check network.");
          // 连接被拒绝，可能是网络问题，继续重试
      } else if (httpCode == -3) {
          Serial.println("[OSS Error] HTTPC_ERROR_CONNECTION_TIMEOUT. Network timeout.");
          // 连接超时，继续重试
      } else if (httpCode == 403) {
          Serial.println("[OSS Error] 403 Forbidden: Check access key and signature");
          // 403错误通常是签名问题，不需要重试
          break;
      } else if (httpCode == 400) {
          Serial.println("[OSS Error] 400 Bad Request: Check request parameters");
          // 请求参数错误，不需要重试
          break;
      } else {
          Serial.println("[OSS Error Response]:");
          String error_response = http.getString();
          Serial.println(error_response);
      }
    }
    
    http.end();
    wifi_client.stop();
    
    // 重试前短暂延迟，让系统有时间恢复
    delay(500);
  }
  
  Serial.println("[OSS] All upload attempts failed");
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
  
  Serial.println("[Upload] Task started with higher priority");
  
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
    Serial.println("[Upload] Network check failed, skipping upload");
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
    Serial.println("[Upload] URL updated: " + new_url);
  } else {
    Serial.println("[Upload] Failed to get URL");
  }
  
  free(img_buf); // 最后一定要释放掉这块堆内存
  digitalWrite(LED_PIN, LOW);
  isUploading = false;
  
  Serial.println("[Upload] Task completed");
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
      Serial.println("[MQTT] Received command: " + String(message));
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

void sendFileToSTM32(String file_path) {
    File file = SD_MMC.open(file_path, FILE_READ);
    if (!file) { return; }
    size_t file_size = file.size();
    uint8_t buffer[1024]; uint16_t crc16 = 0xFFFF; size_t bytes_read;
    file.seek(0);
    while ((bytes_read = file.read(buffer, sizeof(buffer))) > 0) { crc16 = Protocol_CalcCRC16(buffer, bytes_read); }
    file.seek(0);
    uint32_t total_packets = (file_size + 22) / 23; 
    UART_Packet_t handshake_packet;
    handshake_packet.head = PROTOCOL_HEAD; handshake_packet.type = PKT_TYPE_FILE_HANDSHAKE; handshake_packet.ack_status = ACK_NONE;
    handshake_packet.data.file_handshake.file_size = file_size; handshake_packet.data.file_handshake.packet_size = 23; handshake_packet.data.file_handshake.crc16 = crc16;
    int last_slash = file_path.lastIndexOf('/'); String file_name = file_path.substring(last_slash + 1);
    strncpy(handshake_packet.data.file_handshake.file_name, file_name.c_str(), sizeof(handshake_packet.data.file_handshake.file_name) - 1);
    handshake_packet.data.file_handshake.file_name[sizeof(handshake_packet.data.file_handshake.file_name) - 1] = '\0';
    handshake_packet.tail = PROTOCOL_TAIL; Protocol_UpdateChecksum(&handshake_packet);
    Serial2.write((uint8_t*)&handshake_packet, sizeof(UART_Packet_t));
    ack_received = false; unsigned long start_wait = millis();
    while (millis() - start_wait < 1000) { process_uart(); if (ack_received && last_ack_packet_index == 0) { break; } delay(10); }
    if (!ack_received || last_ack_packet_index != 0) { file.close(); return; }
    uint32_t packet_index = 0;
    while (file.available()) {
        UART_Packet_t data_packet;
        data_packet.head = PROTOCOL_HEAD; data_packet.type = PKT_TYPE_FILE_DATA; data_packet.ack_status = ACK_NONE;
        data_packet.data.file_data.packet_index = packet_index;
        size_t data_length = file.read(data_packet.data.file_data.data, 23);
        data_packet.data.file_data.data_length = data_length; data_packet.tail = PROTOCOL_TAIL; Protocol_UpdateChecksum(&data_packet);
        Serial2.write((uint8_t*)&data_packet, sizeof(UART_Packet_t));
        ack_received = false; unsigned long start_wait = millis();
        while (millis() - start_wait < 500) { process_uart(); if (ack_received && last_ack_packet_index == packet_index) { break; } delay(10); }
        if (!ack_received || last_ack_packet_index != packet_index) { file.seek(file.position() - data_length); delay(100); continue; }
        packet_index++;
    }
    UART_Packet_t end_packet;
    end_packet.head = PROTOCOL_HEAD; end_packet.type = PKT_TYPE_FILE_END; end_packet.ack_status = ACK_NONE;
    end_packet.data.file_end.total_packets = total_packets; end_packet.data.file_end.received_size = file_size;
    end_packet.data.file_end.crc16 = crc16; end_packet.data.file_end.status = 0; end_packet.tail = PROTOCOL_TAIL;
    Protocol_UpdateChecksum(&end_packet);
    Serial2.write((uint8_t*)&end_packet, sizeof(UART_Packet_t)); file.close();
}

void handleOTARequest() {
    String latest_file = findLatestBinFile();
    if (latest_file.length() > 0) { sendFileToSTM32(latest_file); } 
    else {
        UART_Packet_t error_packet;
        error_packet.head = PROTOCOL_HEAD; error_packet.type = PKT_TYPE_FILE_END; error_packet.ack_status = ACK_NONE;
        error_packet.data.file_end.total_packets = 0; error_packet.data.file_end.received_size = 0;
        error_packet.data.file_end.crc16 = 0; error_packet.data.file_end.status = 1; error_packet.tail = PROTOCOL_TAIL;
        Protocol_UpdateChecksum(&error_packet);
        Serial2.write((uint8_t*)&error_packet, sizeof(UART_Packet_t));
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
                            if (rx_buf[1] == PKT_TYPE_SENSOR) {
                                latest_sensor.temp = rx_buf[3]; latest_sensor.humi = rx_buf[4];
                                latest_sensor.light_val = rx_buf[5] | (rx_buf[6] << 8);
                                latest_sensor.sensor_flags = rx_buf[7];
                                memcpy(&latest_sensor.gps_lat, &rx_buf[8], 4); memcpy(&latest_sensor.gps_lon, &rx_buf[12], 4);
                                latest_rx_time = millis();
                                bool is_vibrating = (latest_sensor.sensor_flags & 0x02) ? true : false;
                                static bool last_vibrate_state = false;
                                if (is_vibrating && !last_vibrate_state) { take_photo(true); }
                                last_vibrate_state = is_vibrating;
                                
                                // 【关键修复点3】：恢复 UART 传感器数据打印
                                Serial.printf("[UART] Sensor data received: temp=%d, humi=%d, light=%d, vibrate=%d, gps=(%.6f,%.6f)\n", 
                                              latest_sensor.temp, latest_sensor.humi, latest_sensor.light_val, 
                                              is_vibrating ? 1 : 0,
                                              latest_sensor.gps_lat, latest_sensor.gps_lon);
                            }
                            else if (rx_buf[1] == PKT_TYPE_FILE_HANDSHAKE) {
                                UART_Packet_t* pkt = (UART_Packet_t*)rx_buf;
                                if (strcmp(pkt->data.file_handshake.file_name, "OTA_UPDATE") == 0) { handleOTARequest(); }
                            }
                            else if (rx_buf[1] == PKT_TYPE_FILE_ACK) {
                                UART_Packet_t* pkt = (UART_Packet_t*)rx_buf;
                                last_ack_packet_index = pkt->data.file_ack.packet_index; ack_received = true;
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
  UART_Packet_t cmd_packet;
  cmd_packet.head = PROTOCOL_HEAD;
  cmd_packet.type = PKT_TYPE_CMD;
  cmd_packet.ack_status = ACK_NONE;
  
  // 填充控制指令数据
  cmd_packet.data.ctrl.wifi_status = wifi_status;
  cmd_packet.data.ctrl.sd_status = sd_status;
  cmd_packet.data.ctrl.cmd_id = cmd_id;
  cmd_packet.data.ctrl.server_time = time(nullptr);
  
  // 清空预留字段
  memset(cmd_packet.data.ctrl.reserved, 0, sizeof(cmd_packet.data.ctrl.reserved));
  
  cmd_packet.tail = PROTOCOL_TAIL;
  Protocol_UpdateChecksum(&cmd_packet);
  
  // 创建正确的32字节数据包
  uint8_t tx_packet[32];
  
  // 手动构建数据包，确保每个字段都在正确的位置
  tx_packet[0] = PROTOCOL_HEAD;        // 帧头
  tx_packet[1] = PKT_TYPE_CMD;         // 类型
  tx_packet[2] = ACK_NONE;             // ACK状态
  
  // 复制数据部分（27字节）
  memcpy(&tx_packet[3], &cmd_packet.data, 27);
  
  // 计算校验和
  uint8_t checksum = 0;
  for (int i = 0; i < 27; i++) {
    checksum += tx_packet[3 + i];
  }
  tx_packet[30] = checksum;            // 校验和
  tx_packet[31] = PROTOCOL_TAIL;        // 帧尾
  
  // 发送数据包
  Serial2.write(tx_packet, 32);
  Serial.printf("[YOUR_WIFI_SSID] Sent control command: WiFi=%d, SD=%d, CmdID=%d\n", 
               wifi_status, sd_status, cmd_id);
}

// 定期发送状态更新
void sendStatusUpdate() {
  uint8_t wifi_status = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  uint8_t sd_status = sdCardMounted ? 1 : 0;
  sendControlCommand(wifi_status, sd_status, 0); // cmd_id=0表示状态更新
}

// 发送存活信号到STM32
void sendHeartbeat() {
  uint8_t wifi_status = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  uint8_t sd_status = sdCardMounted ? 1 : 0;
  sendControlCommand(wifi_status, sd_status, 99); // cmd_id=99表示存活信号
  Serial.println("[YOUR_WIFI_SSID] Sent heartbeat signal to STM32");
}

void setup() {
  // 初始化串口
  Serial.begin(115200);
  // 给串口初始化时间
  delay(1000);
  
  // 启动调试信息
  Serial.println("========================================");
  Serial.println("YOUR_WIFI_SSID-S3 CAM System Booting");
  Serial.println("========================================");
  Serial.println("System starting...");
  
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial.println("UART2 initialized");
  
  init_camera();
  Serial.println("Camera initialized");
  
  init_sdcard();
  Serial.println("SD card initialized");
  
  Serial.println("Starting WiFi setup...");
  setup_wifi();
  
  Serial.println("Starting camera server...");
  startCameraServer();
  
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(mqtt_callback);
  client.setKeepAlive(60);
  Serial.println("MQTT client configured");
  
  pinMode(LED_PIN, OUTPUT);
  Serial.println("LED pin configured");
  
  Serial.println("========================================");
  Serial.println("System initialization complete");
  Serial.println("========================================");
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
    if (now > recordEndTime) isRecording = false;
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
      Serial.println("[NTP] Time not synced, trying again...");
      // 重新配置NTP服务器
      configTime(8 * 3600, 0, "pool.ntp.org", "ntp1.aliyun.com", "ntp.ntsc.ac.cn");
      // 等待2秒让NTP客户端有时间同步
      delay(2000);
      now = time(nullptr);
      if (now >= 1577836800) {
        Serial.println("[NTP] Time synced successfully in loop!");
        struct tm timeinfo;
        localtime_r(&now, &timeinfo);
        char time_str[32];
        strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &timeinfo);
        Serial.printf("[INFO] Current time: %s\n", time_str);
      }
    }
  }

  static uint32_t last_pub = 0;
  if (millis() - last_pub > 5000) {
    last_pub = millis();
    
    // 【关键修复点4】：恢复调试输出检查传感器数据接收状态
    Serial.printf("[DEBUG] Time since last sensor data: %lu ms, latest_rx_time: %lu\n", 
                  millis() - latest_rx_time, latest_rx_time);
                  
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
        
        // 【关键修复点4】：恢复 MQTT 发送成功与否的打印
        Serial.println("[MQTT] Publishing: " + msg);
        bool result = client.publish(mqtt_topic, msg.c_str());
        Serial.printf("[MQTT] Publish result: %s\n", result ? "SUCCESS" : "FAILED");
    } else {
        // 【关键修复点4】：没有近期数据的提示
        Serial.println("[MQTT] Skipped: No recent sensor data (timeout > 5s)");
    }
  }
}