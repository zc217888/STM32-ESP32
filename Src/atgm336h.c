#include "atgm336h.h"
#include "usart.h" // 确保这里引用了 huart3 所在的头文件

GPS_Data_t g_gps_data = {0};

// 环形缓冲区变量
static uint8_t rx_buffer[GPS_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t rx_byte; 
static UART_HandleTypeDef *gps_huart;

// 辅助：NMEA ddmm.mmmm -> Decimal dd.dddd
static double NMEA_To_Decimal(double nmea_coord) {
    uint16_t degrees = (uint16_t)(nmea_coord / 100);
    double minutes = nmea_coord - (degrees * 100);
    return degrees + (minutes / 60.0);
}

// 解析 GNRMC 语句
static void Parse_GNRMC(char *line) {
    // 示例: $GNRMC,123519.000,A,2230.1234,N,11400.5678,E,0.05,,290126,,,A*78
    // 注意：strtok 会修改原字符串，所以 line_buffer 的内容会被破坏，这是正常的
    
    char *token;
    int field_index = 0;

    token = strtok(line, ","); // 获取第一个 token ($GNRMC)
    
    while (token != NULL) {
        switch (field_index) {
            case 1: // UTC 时间
                if(strlen(token) >= 6) {
                    sscanf(token, "%2hhu%2hhu%2hhu", &g_gps_data.hour, &g_gps_data.min, &g_gps_data.sec);
                    g_gps_data.hour = (g_gps_data.hour + 8) % 24; // 东八区
                }
                break;
            case 2: // 状态 (A/V)
                g_gps_data.isValid = (strcmp(token, "A") == 0) ? 1 : 0;
                break;
            case 3: // 纬度
                if (g_gps_data.isValid) g_gps_data.latitude = NMEA_To_Decimal(atof(token));
                break;
            case 4: // N/S
                 // 简单处理，如果是南半球暂不处理负号，一般都在北半球
                break;
            case 5: // 经度
                if (g_gps_data.isValid) g_gps_data.longitude = NMEA_To_Decimal(atof(token));
                break;
            case 6: // E/W
                break;
            case 7: // 速度
                if (g_gps_data.isValid) g_gps_data.speed = atof(token) * 1.852f;
                break;
        }
        token = strtok(NULL, ","); // 获取下一个
        field_index++;
    }
}

// ================= 接口函数 =================

void ATGM336H_Init(UART_HandleTypeDef *huart) {
    gps_huart = huart;
    // 开启中断接收 1 字节
    HAL_UART_Receive_IT(gps_huart, &rx_byte, 1);
}

void ATGM336H_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    // 检查 gps_huart 是否为 NULL
    if (gps_huart != NULL && huart->Instance == gps_huart->Instance) {
        // 保存接收到的字节，避免被覆盖
        uint8_t received_byte = rx_byte;
        
        // 入队 - 关闭中断防止竞争条件
        __disable_irq();
        rx_buffer[rx_head] = received_byte;
        rx_head = (rx_head + 1) % GPS_RX_BUFFER_SIZE;
        
        // 如果缓冲区满了，挤掉旧数据 (tail 前移)
        if (rx_head == rx_tail) {
            rx_tail = (rx_tail + 1) % GPS_RX_BUFFER_SIZE;
        }
        __enable_irq();
        
        // 继续接收
        HAL_UART_Receive_IT(gps_huart, &rx_byte, 1);
    }
}

// 全局变量：用于存储最新的NMEA数据（用于调试）
char g_last_nmea_data[GPS_LINE_BUFFER_SIZE] = {0};
volatile uint32_t g_nmea_line_count = 0;

void ATGM336H_Process(void) {
    static char line_buffer[GPS_LINE_BUFFER_SIZE];
    static uint8_t line_idx = 0;
    
    // 只要缓冲区不为空，就处理数据
    while (rx_tail != rx_head) {
        uint8_t ch = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % GPS_RX_BUFFER_SIZE;
        
        if (ch == '\n') { // 读到一行结束
            line_buffer[line_idx] = '\0'; // 封口
            
            // 保存最新的NMEA数据（用于调试）
            strncpy(g_last_nmea_data, line_buffer, GPS_LINE_BUFFER_SIZE - 1);
            g_nmea_line_count++;

            // 判断是否是我们想要的数据头
            if (strncmp(line_buffer, "$GNRMC", 6) == 0 || strncmp(line_buffer, "$GPRMC", 6) == 0) {
                Parse_GNRMC(line_buffer);
            }

            line_idx = 0; // 重置 buffer 准备接收下一行
        } 
        else if (ch != '\r') {
            if (line_idx < GPS_LINE_BUFFER_SIZE - 1) {
                line_buffer[line_idx++] = ch;
            }
        }
    }
}