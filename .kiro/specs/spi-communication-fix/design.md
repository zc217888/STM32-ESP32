# Design Document

## Overview

This document provides the detailed design for fixing SPI communication issues between STM32F407 (master) and ESP32-S3 (slave). The root causes identified are:

1. **SPI Mode Mismatch**: ESP32 configured as mode=1 (CPOL=0, CPHA=1) while protocol specifies mode=0 (CPOL=0, CPHA=0)
2. **Insufficient Timing Delays**: CS assertion and handshake delays too short for slave preparation
3. **Buffer Allocation Issues**: ESP32 using non-DMA-capable memory (MALLOC_CAP_INTERNAL instead of MALLOC_CAP_DMA)
4. **Data Corruption**: Resulting in wrong packet headers (0x33, 0xFF instead of 0xA5)

## Architecture

### Communication Flow

```
STM32 (Master)                           ESP32 (Slave)
     |                                        |
     |  1. Wait for Handshake (PB0=LOW)      |
     |<---------------------------------------|
     |        GPIO47 pulled LOW               |
     |                                        |
     |  2. Delay 5ms (slave prep time)       |
     |                                        |
     |  3. Assert CS (PA15=LOW)              |
     |--------------------------------------->|
     |                                        |
     |  4. Delay 2ms (CS setup time)         |
     |                                        |
     |  5. SPI TransmitReceive (32 bytes)    |
     |<-------------------------------------->|
     |        Full-duplex exchange            |
     |                                        |
     |  6. Delay 1ms (CS hold time)          |
     |                                        |
     |  7. Deassert CS (PA15=HIGH)           |
     |--------------------------------------->|
     |                                        |
     |  8. Validate received packet          |
     |                                        |
     |  9. Prepare next packet with ACK      |
     |                                        |
     |<---------------------------------------|
     |        GPIO47 pulled HIGH              |
     |                                        |
     | 10. Delay 200ms (cycle period)        |
     |                                        |
```

### SPI Configuration Matrix

| Parameter | STM32 Master | ESP32 Slave | Status |
|-----------|--------------|-------------|--------|
| SPI Mode | Mode 0 (CPOL=0, CPHA=0) | Mode 0 (CPOL=0, CPHA=0) | ❌ Fix needed |
| Clock Frequency | 2 MHz | Up to 10 MHz | ✅ OK |
| Data Format | MSB First | MSB First | ✅ OK |
| Data Size | 8-bit | 8-bit | ✅ OK |
| CS Control | Software (PA15) | Hardware (GPIO41) | ✅ OK |
| DMA | Disabled | Disabled | ✅ OK |

## Components and Interfaces

### 1. STM32 SPI Master Module (Src/freertos.c - Task_WIFI)

**Current Issues:**
- CS delay before transmission: 2ms (adequate)
- No delay after transmission before CS deassert
- No handshake delay after detection
- SPI mode verification needed

**Design Changes:**

```c
// Enhanced timing parameters
#define SPI_HANDSHAKE_DELAY_MS    5    // Wait after handshake detection
#define SPI_CS_SETUP_DELAY_MS     2    // Wait after CS assertion
#define SPI_CS_HOLD_DELAY_MS      1    // Wait before CS deassertion
#define SPI_CYCLE_DELAY_MS        200  // Delay between transactions

// Enhanced error handling
#define SPI_MAX_RETRIES           3    // Maximum retransmission attempts
#define SPI_FAILURE_THRESHOLD     5    // Consecutive failures before reset

// State tracking
typedef struct {
    uint32_t tx_count;
    uint32_t rx_count;
    uint32_t error_count;
    uint32_t retry_count;
    uint8_t  last_ack_status;
    uint8_t  consecutive_failures;
} SPI_Stats_t;
```

**Modified Transaction Sequence:**

```c
// 1. Wait for handshake with timeout
uint32_t handshake_timeout = HAL_GetTick();
while (HAL_GPIO_ReadPin(ESP_READY_GPIO_Port, ESP_READY_Pin) == GPIO_PIN_SET) {
    if (HAL_GetTick() - handshake_timeout > 1000) {
        // Log timeout warning
        break;
    }
    osDelay(1);
}

// 2. Handshake detected, wait for slave preparation
osDelay(SPI_HANDSHAKE_DELAY_MS);

// 3. Assert CS
HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);

// 4. CS setup delay
osDelay(SPI_CS_SETUP_DELAY_MS);

// 5. Perform SPI transaction
HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, 
    (uint8_t*)&tx_buf, (uint8_t*)&rx_buf, 
    sizeof(SPI_Packet_t), 100);

// 6. CS hold delay
osDelay(SPI_CS_HOLD_DELAY_MS);

// 7. Deassert CS
HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);

// 8. Validate and process
```

### 2. ESP32 SPI Slave Module (slave/SPITEST.ino)

**Current Issues:**
- SPI mode configured as mode=1, should be mode=0
- Buffer allocation using MALLOC_CAP_INTERNAL, should use MALLOC_CAP_DMA
- No explicit buffer alignment verification

**Design Changes:**

```cpp
// Corrected SPI configuration
spi_slave_interface_config_t slvcfg = {
    .spics_io_num = SPI_CS,
    .flags = 0,
    .queue_size = 3,
    .mode = 0,  // ❌ CRITICAL FIX: Change from 1 to 0
    .post_setup_cb = on_setup_done,
    .post_trans_cb = on_trans_done
};

// Corrected buffer allocation
recv_buffer = (uint8_t *)heap_caps_malloc(
    sizeof(SPI_Packet_t), 
    MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL  // ❌ CRITICAL FIX: Add DMA capability
);
send_buffer = (uint8_t *)heap_caps_malloc(
    sizeof(SPI_Packet_t), 
    MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL  // ❌ CRITICAL FIX: Add DMA capability
);

// Verify buffer alignment
if (((uint32_t)recv_buffer % 4) != 0 || ((uint32_t)send_buffer % 4) != 0) {
    Serial.println("ERROR: Buffers not 4-byte aligned!");
}
```

### 3. Enhanced Packet Validation

**Current Implementation:**
```c
static inline uint8_t Protocol_ValidatePacket(const SPI_Packet_t *packet)
{
    if (packet->head != PROTOCOL_HEAD || packet->tail != PROTOCOL_TAIL)
        return 0;
    if (packet->type != PKT_TYPE_SENSOR && packet->type != PKT_TYPE_CMD)
        return 0;
    uint8_t expected_checksum = Protocol_CalcChecksum(packet);
    if (packet->checksum != expected_checksum)
        return 0;
    return 1;
}
```

**Enhanced Implementation:**
```c
typedef enum {
    VALIDATE_OK = 0,
    VALIDATE_ERR_HEADER,
    VALIDATE_ERR_TAIL,
    VALIDATE_ERR_TYPE,
    VALIDATE_ERR_CHECKSUM
} ValidationError_t;

static inline ValidationError_t Protocol_ValidatePacketEx(
    const SPI_Packet_t *packet, 
    char *error_msg, 
    size_t msg_len)
{
    if (packet->head != PROTOCOL_HEAD) {
        snprintf(error_msg, msg_len, 
            "Invalid header: 0x%02X (expected 0x%02X)", 
            packet->head, PROTOCOL_HEAD);
        return VALIDATE_ERR_HEADER;
    }
    
    if (packet->tail != PROTOCOL_TAIL) {
        snprintf(error_msg, msg_len, 
            "Invalid tail: 0x%02X (expected 0x%02X)", 
            packet->tail, PROTOCOL_TAIL);
        return VALIDATE_ERR_TAIL;
    }
    
    if (packet->type != PKT_TYPE_SENSOR && packet->type != PKT_TYPE_CMD) {
        snprintf(error_msg, msg_len, 
            "Invalid type: 0x%02X", packet->type);
        return VALIDATE_ERR_TYPE;
    }
    
    uint8_t expected = Protocol_CalcChecksum(packet);
    if (packet->checksum != expected) {
        snprintf(error_msg, msg_len, 
            "Checksum mismatch: got 0x%02X, expected 0x%02X", 
            packet->checksum, expected);
        return VALIDATE_ERR_CHECKSUM;
    }
    
    return VALIDATE_OK;
}
```

### 4. Debug Logging System

**Log Levels:**
- ERROR: Critical failures (header/tail mismatch, persistent errors)
- WARN: Recoverable issues (checksum errors, retries)
- INFO: Normal operation (successful transactions)
- DEBUG: Detailed packet contents (enabled via compile flag)

**STM32 Logging:**
```c
#define SPI_DEBUG_LEVEL 2  // 0=ERROR, 1=WARN, 2=INFO, 3=DEBUG

#define SPI_LOG_ERROR(fmt, ...) \
    if (SPI_DEBUG_LEVEL >= 0) { \
        char msg[128]; \
        snprintf(msg, sizeof(msg), "[SPI_ERR] " fmt "\r\n", ##__VA_ARGS__); \
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    }

#define SPI_LOG_INFO(fmt, ...) \
    if (SPI_DEBUG_LEVEL >= 2) { \
        char msg[128]; \
        snprintf(msg, sizeof(msg), "[SPI_INFO] " fmt "\r\n", ##__VA_ARGS__); \
        HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 50); \
    }
```

**ESP32 Logging:**
```cpp
#define SPI_DEBUG_LEVEL 2  // 0=ERROR, 1=WARN, 2=INFO, 3=DEBUG

#define SPI_LOG_ERROR(fmt, ...) \
    if (SPI_DEBUG_LEVEL >= 0) { \
        Serial.printf("[SPI_ERR] " fmt "\n", ##__VA_ARGS__); \
    }

#define SPI_LOG_INFO(fmt, ...) \
    if (SPI_DEBUG_LEVEL >= 2) { \
        Serial.printf("[SPI_INFO] " fmt "\n", ##__VA_ARGS__); \
    }
```

### 5. Test Mode Implementation

**STM32 Test Patterns:**
```c
typedef enum {
    TEST_PATTERN_AA = 0xAA,  // Alternating bits
    TEST_PATTERN_55 = 0x55,  // Alternating bits (inverted)
    TEST_PATTERN_00 = 0x00,  // All zeros
    TEST_PATTERN_FF = 0xFF   // All ones
} TestPattern_t;

void SPI_SendTestPattern(TestPattern_t pattern) {
    memset(&tx_buf, pattern, sizeof(SPI_Packet_t));
    tx_buf.head = PROTOCOL_HEAD;
    tx_buf.type = PKT_TYPE_SENSOR;
    tx_buf.tail = PROTOCOL_TAIL;
    Protocol_UpdateChecksum(&tx_buf);
}
```

**ESP32 Loopback Mode:**
```cpp
bool loopback_mode = false;

void loop() {
    // ... existing code ...
    
    if (loopback_mode) {
        // Copy received packet to send buffer
        memcpy(send_packet, recv_packet, sizeof(SPI_Packet_t));
        // Update ACK to indicate loopback
        send_packet->ack_status = ACK_SUCCESS;
        Protocol_UpdateChecksum(send_packet);
    }
    
    // ... existing code ...
}
```

## Data Models

### SPI Statistics Structure

```c
typedef struct {
    uint32_t total_transactions;
    uint32_t successful_rx;
    uint32_t failed_rx;
    uint32_t header_errors;
    uint32_t tail_errors;
    uint32_t checksum_errors;
    uint32_t type_errors;
    uint32_t timeout_errors;
    uint32_t retry_count;
    uint32_t reset_count;
    float    success_rate;
} SPI_Statistics_t;
```

### Configuration Structure

```c
typedef struct {
    uint8_t  debug_level;
    uint8_t  enable_test_mode;
    uint8_t  enable_loopback;
    uint16_t handshake_timeout_ms;
    uint8_t  max_retries;
    uint8_t  failure_threshold;
} SPI_Config_t;
```

## Error Handling

### Error Recovery Strategy

1. **Single Packet Failure**
   - Log error with details
   - Set ACK_FAILURE in next packet
   - Continue operation

2. **Retry Logic (3 attempts)**
   - On ACK_FAILURE received: retransmit same packet
   - Increment retry counter
   - Log retry attempt
   - If 3 retries fail: proceed to next packet

3. **Persistent Failures (5 consecutive)**
   - Log critical error
   - Reset SPI peripheral
   - Reinitialize buffers
   - Reset statistics
   - Resume operation

4. **Handshake Timeout (1 second)**
   - Log warning
   - Skip this cycle
   - Continue monitoring

### Error Reporting

```c
void SPI_ReportError(ValidationError_t error, const SPI_Packet_t *packet) {
    char msg[200];
    
    switch (error) {
        case VALIDATE_ERR_HEADER:
            snprintf(msg, sizeof(msg), 
                "Header error: got 0x%02X, expected 0x%02X. "
                "First 8 bytes: %02X %02X %02X %02X %02X %02X %02X %02X",
                packet->head, PROTOCOL_HEAD,
                ((uint8_t*)packet)[0], ((uint8_t*)packet)[1],
                ((uint8_t*)packet)[2], ((uint8_t*)packet)[3],
                ((uint8_t*)packet)[4], ((uint8_t*)packet)[5],
                ((uint8_t*)packet)[6], ((uint8_t*)packet)[7]);
            break;
        // ... other cases ...
    }
    
    SPI_LOG_ERROR("%s", msg);
}
```

## Testing Strategy

### Unit Tests

1. **Packet Validation Tests**
   - Test valid packets (should pass)
   - Test invalid header (should fail with VALIDATE_ERR_HEADER)
   - Test invalid tail (should fail with VALIDATE_ERR_TAIL)
   - Test invalid checksum (should fail with VALIDATE_ERR_CHECKSUM)
   - Test invalid type (should fail with VALIDATE_ERR_TYPE)

2. **Checksum Calculation Tests**
   - Test known packet with known checksum
   - Test all-zero packet
   - Test all-FF packet
   - Test alternating pattern

### Integration Tests

1. **Loopback Test**
   - Enable loopback mode on ESP32
   - Send 100 test packets from STM32
   - Verify received packets match sent packets
   - Calculate success rate (should be >99%)

2. **Pattern Test**
   - Send 0xAA pattern (25 packets)
   - Send 0x55 pattern (25 packets)
   - Send 0x00 pattern (25 packets)
   - Send 0xFF pattern (25 packets)
   - Verify all patterns received correctly

3. **Stress Test**
   - Continuous transmission for 1 hour
   - Monitor error rate
   - Verify automatic recovery from transient errors
   - Check for memory leaks

### System Tests

1. **Normal Operation Test**
   - Run system with real sensor data
   - Monitor for 24 hours
   - Verify data integrity
   - Check error logs

2. **Error Injection Test**
   - Manually corrupt packets
   - Verify error detection
   - Verify ACK_FAILURE response
   - Verify retry mechanism

3. **Timing Verification**
   - Use oscilloscope to measure:
     - Handshake to CS delay (should be ~5ms)
     - CS to SPI start delay (should be ~2ms)
     - SPI end to CS release delay (should be ~1ms)
   - Verify SPI clock frequency (should be 2MHz)
   - Verify SPI mode (CPOL=0, CPHA=0)

## Performance Considerations

### Timing Budget

- Handshake detection: <1ms
- Handshake delay: 5ms
- CS setup: 2ms
- SPI transaction: ~0.13ms (32 bytes @ 2MHz)
- CS hold: 1ms
- Validation: <0.1ms
- Total per transaction: ~8.3ms
- Cycle period: 200ms
- Utilization: ~4.2%

### Memory Usage

- STM32 buffers: 2 × 32 bytes = 64 bytes
- ESP32 buffers: 2 × 32 bytes = 64 bytes (DMA-capable)
- Statistics: ~40 bytes
- Total: ~170 bytes per device

### CPU Usage

- STM32: <5% (mostly idle waiting)
- ESP32: <5% (event-driven)

## Implementation Priority

1. **Critical (Must fix immediately)**
   - Fix ESP32 SPI mode from 1 to 0
   - Fix ESP32 buffer allocation to use MALLOC_CAP_DMA
   - Add timing delays (handshake, CS setup, CS hold)

2. **High (Fix in same session)**
   - Implement enhanced validation with detailed error messages
   - Add debug logging system
   - Implement retry logic

3. **Medium (Can defer)**
   - Add test mode and loopback mode
   - Implement statistics tracking
   - Add configuration system

4. **Low (Nice to have)**
   - Oscilloscope timing verification
   - Long-term stress testing
   - Performance optimization
