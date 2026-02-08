#include <Arduino.h>
#include <driver/spi_slave.h>
#include <esp_heap_caps.h>
#include "protocol.h"

/* 引脚定义 */
#define SPI_MOSI      14
#define SPI_MISO      21
#define SPI_SCK       42
#define SPI_CS        41
#define SPI_HANDSHAKE 47

/* 变量定义 - 使用静态局部变量避免全局初始化顺序问题 */
static uint8_t *recv_buffer = NULL;
static uint8_t *send_buffer = NULL;
static SPI_Packet_t *recv_packet = NULL;
static SPI_Packet_t *send_packet = NULL;
static spi_slave_transaction_t t;

// 中断回调函数
void IRAM_ATTR on_setup_done(spi_slave_transaction_t *trans) {
    digitalWrite(SPI_HANDSHAKE, LOW);
}

void IRAM_ATTR on_trans_done(spi_slave_transaction_t *trans) {
    digitalWrite(SPI_HANDSHAKE, HIGH);
}

void setup() {
    delay(1000);
    Serial.begin(115200);
    Serial.println("\n=== FIXED SPI SLAVE ===");
    
    // 动态分配缓冲区（在 setup 中初始化，避免全局初始化顺序问题）
    Serial.println("Test 1: Buffer Allocation");
    recv_buffer = (uint8_t *)heap_caps_malloc(sizeof(SPI_Packet_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    send_buffer = (uint8_t *)heap_caps_malloc(sizeof(SPI_Packet_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    recv_packet = (SPI_Packet_t *)recv_buffer;
    send_packet = (SPI_Packet_t *)send_buffer;
    
    // 打印缓冲区地址
    Serial.printf("Recv Buffer Address: %p\n", recv_packet);
    Serial.printf("Send Buffer Address: %p\n", send_packet);
    
    // 检查内存分配
    if (recv_packet == NULL || send_packet == NULL) {
        Serial.println("RESULT: FAIL (Memory allocation error!)");
        while(1);
    }
    
    if ((uint32_t)recv_packet < 0x3FC00000 || (uint32_t)recv_packet > 0x403FFFFF ||
        (uint32_t)send_packet < 0x3FC00000 || (uint32_t)send_packet > 0x403FFFFF) {
        Serial.println("RESULT: FAIL (Invalid address!)");
        while(1);
    }
    
    Serial.println("RESULT: OK (Memory allocation success!)");
    
    // 初始化数据
    Serial.println("Test 2: Buffer Initialization");
    memset(recv_packet, 0, sizeof(SPI_Packet_t));
    memset(send_packet, 0, sizeof(SPI_Packet_t));
    Protocol_InitPacket(send_packet, PKT_TYPE_CMD);
    Protocol_UpdateChecksum(send_packet);
    Serial.println("Buffer Initialization OK!");
    
    // 初始化引脚
    pinMode(SPI_HANDSHAKE, OUTPUT);
    digitalWrite(SPI_HANDSHAKE, HIGH);
    
    // 配置 SPI
    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MOSI,
        .miso_io_num = SPI_MISO,
        .sclk_io_num = SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(SPI_Packet_t)
    };
    
    spi_slave_interface_config_t slvcfg = {
        .spics_io_num = SPI_CS,
        .flags = 0,
        .queue_size = 3,
        .mode = 1,
        .post_setup_cb = on_setup_done,
        .post_trans_cb = on_trans_done
    };
    
    // 初始化 SPI 从机
    Serial.println("Test 3: SPI Initialization");
    esp_err_t ret = spi_slave_initialize(SPI2_HOST, &buscfg, &slvcfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        Serial.printf("SPI slave init failed: %d\n", ret);
        while(1);
    }
    Serial.println("SPI slave init OK!");
    
    // 挂起第一个任务
    Serial.println("Test 4: Queue First Transaction");
    memset(&t, 0, sizeof(t));
    t.length = sizeof(SPI_Packet_t) * 8;
    t.tx_buffer = send_packet;
    t.rx_buffer = recv_packet;
    ret = spi_slave_queue_trans(SPI2_HOST, &t, portMAX_DELAY);
    if (ret != ESP_OK) {
        Serial.printf("Queue trans failed: %d\n", ret);
        while(1);
    }
    Serial.println("Queue trans OK!");
    
    Serial.println("Setup Complete. Waiting for STM32...");
    Serial.printf("Expected STM32 packet type: 0x%02X\n", PKT_TYPE_SENSOR);
    Serial.printf("ESP32 sending packet type: 0x%02X\n", PKT_TYPE_CMD);
}

void loop() {
    static unsigned long last_debug_time = 0;
    static unsigned long last_sensor_time = 0;
    static int packet_count = 0;
    static int valid_packet_count = 0;
    static int invalid_packet_count = 0;
    
    spi_slave_transaction_t *r_trans;
    
    if (spi_slave_get_trans_result(SPI2_HOST, &r_trans, portMAX_DELAY) == ESP_OK) {
        packet_count++;
        
        // 每10个数据包输出一次调试信息，减少输出频率
        if (millis() - last_debug_time > 1000 || packet_count % 10 == 0) {
            last_debug_time = millis();
            
            // 打印接收数据包的关键信息
            Serial.printf("[DEBUG] 数据包 #%d:\n", packet_count);
            Serial.printf("  Head: 0x%02X, Tail: 0x%02X\n", recv_packet->head, recv_packet->tail);
            Serial.printf("  Type: 0x%02X, ACK: %d\n", recv_packet->type, recv_packet->ack_status);
            Serial.printf("  Checksum: 0x%02X\n", recv_packet->checksum);
            // 打印传感器数据的原始值，确认是否收到了数据
            Serial.printf("  传感器数据预览: 温度=%d, 湿度=%d, 光照=%d\n", 
                          recv_packet->data.sensor.temp, 
                          recv_packet->data.sensor.humi,
                          recv_packet->data.sensor.light_val);
            
            // 打印整个数据包的原始十六进制数据，确认收到的完整数据
            Serial.printf("  原始数据 (32字节): ");
            for (int i = 0; i < sizeof(SPI_Packet_t); i++) {
                Serial.printf("%02X ", ((uint8_t*)recv_packet)[i]);
            }
            Serial.printf("\n");
        }
        
        // 打印接收到的数据包内容（每10个包打印一次）
        static int recv_packet_count = 0;
        recv_packet_count++;
        if (recv_packet_count % 10 == 0) {
            Serial.printf("[DEBUG] 接收数据包 #%d:\n", recv_packet_count);
            Serial.printf("  Head: 0x%02X, Tail: 0x%02X\n", recv_packet->head, recv_packet->tail);
            Serial.printf("  Type: 0x%02X, ACK: %d\n", recv_packet->type, recv_packet->ack_status);
            Serial.printf("  Checksum: 0x%02X\n", recv_packet->checksum);
            Serial.printf("  传感器数据预览: 温度=%d, 湿度=%d, 光照=%d\n", 
                          recv_packet->data.sensor.temp, 
                          recv_packet->data.sensor.humi,
                          recv_packet->data.sensor.light_val);
            Serial.printf("  原始数据 (32字节): ");
            for (int i = 0; i < sizeof(SPI_Packet_t); i++) {
                Serial.printf("%02X ", ((uint8_t*)recv_packet)[i]);
            }
            Serial.printf("\n");
        }

        // 检查帧头和帧尾是否正确
        if (recv_packet->head == PROTOCOL_HEAD && recv_packet->tail == PROTOCOL_TAIL) {
            // 检查包类型是否为传感器数据
            if (recv_packet->type == PKT_TYPE_SENSOR) {
                valid_packet_count++;
                // 显示详细的传感器数据
                if (millis() - last_sensor_time > 1000) {
                    last_sensor_time = millis();
                    Serial.printf("[RX OK] 传感器数据:\n");
                    Serial.printf("  温度:%d℃ 湿度:%d%% 光照:%d\n", 
                                  recv_packet->data.sensor.temp, 
                                  recv_packet->data.sensor.humi,
                                  recv_packet->data.sensor.light_val);
                    Serial.printf("  传感器标志: 0x%02X\n", recv_packet->data.sensor.sensor_flags);
                    Serial.printf("  人体检测:%s 霍尔传感器:%s\n", 
                                  (recv_packet->data.sensor.sensor_flags & 0x01) ? "有" : "无",
                                  (recv_packet->data.sensor.sensor_flags & 0x02) ? "有" : "无");
                    Serial.printf("  GPS: %.4f, %.4f\n", 
                                  recv_packet->data.sensor.gps_lat, 
                                  recv_packet->data.sensor.gps_lon);
                    Serial.printf("  有效包数: %d, 无效包数: %d\n", valid_packet_count, invalid_packet_count);
                }
                send_packet->ack_status = ACK_SUCCESS;
            } else {
                invalid_packet_count++;
                if (millis() - last_sensor_time > 1000) {
                    last_sensor_time = millis();
                    Serial.printf("[ERR] 包类型错误 (Type: 0x%02X, 期望: 0x%01)\n", 
                                  recv_packet->type);
                }
                send_packet->ack_status = ACK_FAILURE;
            }
        } else {
            invalid_packet_count++;
            if (millis() - last_sensor_time > 1000) {
                last_sensor_time = millis();
                Serial.printf("[ERR] 包校验失败 (Head: 0x%02X Tail:0x%02X)\n", 
                              recv_packet->head, recv_packet->tail);
            }
            send_packet->ack_status = ACK_FAILURE;
        }

        // 打印准备发送的回复包内容
        if (recv_packet_count % 10 == 0) {
            Serial.printf("[DEBUG] 准备发送回复包:\n");
            Serial.printf("  Head: 0x%02X, Tail: 0x%02X\n", send_packet->head, send_packet->tail);
            Serial.printf("  Type: 0x%02X, ACK: %d\n", send_packet->type, send_packet->ack_status);
            Serial.printf("  校验和将在更新后计算\n");
        }

        // 更新回复包的校验和
        Protocol_UpdateChecksum(send_packet);

        // 打印要发送的回复包内容
        static int send_packet_count = 0;
        send_packet_count++;
        if (send_packet_count % 10 == 0) {
            Serial.printf("[DEBUG] 发送回复包 #%d:\n", send_packet_count);
            Serial.printf("  Head: 0x%02X, Tail: 0x%02X\n", send_packet->head, send_packet->tail);
            Serial.printf("  Type: 0x%02X, ACK: %d\n", send_packet->type, send_packet->ack_status);
            Serial.printf("  Checksum: 0x%02X\n", send_packet->checksum);
            Serial.printf("  原始数据 (32字节): ");
            for (int i = 0; i < sizeof(SPI_Packet_t); i++) {
                Serial.printf("%02X ", ((uint8_t*)send_packet)[i]);
            }
            Serial.printf("\n");
        }

        // 准备下一次传输
        memset(&t, 0, sizeof(t));
        t.length = sizeof(SPI_Packet_t) * 8;
        t.tx_buffer = send_packet;
        t.rx_buffer = recv_packet;
        spi_slave_queue_trans(SPI2_HOST, &t, portMAX_DELAY);
    }
}