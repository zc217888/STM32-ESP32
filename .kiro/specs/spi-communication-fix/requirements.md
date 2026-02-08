# Requirements Document

## Introduction

This document defines the requirements for fixing the SPI communication issues between STM32F407 (master) and ESP32-S3 (slave). The current implementation shows data corruption with incorrect packet headers (0x33, 0xFF instead of 0xA5) and checksum mismatches, indicating timing synchronization or SPI mode configuration problems.

## Glossary

- **STM32_Master**: The STM32F407 microcontroller acting as SPI master, sending sensor data
- **ESP32_Slave**: The ESP32-S3 microcontroller acting as SPI slave, receiving sensor data and sending control commands
- **SPI_Packet**: A 32-byte data structure containing header, type, ACK, payload, checksum, and tail
- **Handshake_Signal**: GPIO signal (PB0 on STM32, GPIO47 on ESP32) used to indicate slave readiness
- **CS_Signal**: Chip Select signal (PA15 on STM32, GPIO41 on ESP32) to control SPI transaction
- **SPI_Mode**: SPI clock polarity and phase configuration (CPOL, CPHA)
- **Packet_Header**: The first byte of SPI_Packet, should be 0xA5
- **Packet_Tail**: The last byte of SPI_Packet, should be 0x5A
- **Checksum**: Sum of 27 data bytes, used for error detection

## Requirements

### Requirement 1

**User Story:** As a system integrator, I want the SPI communication to use consistent timing parameters, so that data packets are transmitted without corruption

#### Acceptance Criteria

1. WHEN STM32_Master initiates SPI transmission, THE STM32_Master SHALL wait at least 2ms after asserting CS_Signal before starting data transfer
2. WHEN ESP32_Slave detects CS_Signal assertion, THE ESP32_Slave SHALL be ready to receive data within 2ms
3. WHEN SPI transmission completes, THE STM32_Master SHALL wait at least 1ms before deasserting CS_Signal
4. WHEN Handshake_Signal is asserted by ESP32_Slave, THE STM32_Master SHALL wait at least 5ms before initiating SPI transaction
5. WHEN SPI transaction completes, THE ESP32_Slave SHALL deassert Handshake_Signal within 100us

### Requirement 2

**User Story:** As a firmware developer, I want both devices to use identical SPI mode configuration, so that clock and data signals are correctly interpreted

#### Acceptance Criteria

1. THE STM32_Master SHALL configure SPI3 with CPOL=0 and CPHA=0 (SPI Mode 0)
2. THE ESP32_Slave SHALL configure SPI2 with mode=0 (CPOL=0, CPHA=0)
3. THE STM32_Master SHALL configure SPI clock frequency to 2MHz or lower
4. THE ESP32_Slave SHALL support SPI clock frequency up to 2MHz
5. THE STM32_Master SHALL configure SPI data format as MSB first
6. THE ESP32_Slave SHALL configure SPI data format as MSB first

### Requirement 3

**User Story:** As a system tester, I want packet validation to detect and report specific error types, so that I can diagnose communication issues

#### Acceptance Criteria

1. WHEN Packet_Header is not 0xA5, THE receiving device SHALL report "Invalid header" error with actual header value
2. WHEN Packet_Tail is not 0x5A, THE receiving device SHALL report "Invalid tail" error with actual tail value
3. WHEN Checksum does not match calculated value, THE receiving device SHALL report "Checksum mismatch" error with expected and actual values
4. WHEN packet type is neither 0x01 nor 0x02, THE receiving device SHALL report "Invalid packet type" error
5. WHEN any validation error occurs, THE receiving device SHALL set ACK status to ACK_FAILURE (2)

### Requirement 4

**User Story:** As a developer, I want comprehensive debug logging during SPI transactions, so that I can identify the root cause of communication failures

#### Acceptance Criteria

1. WHEN STM32_Master sends a packet, THE STM32_Master SHALL log packet header, type, ACK, checksum, and first 8 bytes of payload
2. WHEN STM32_Master receives a packet, THE STM32_Master SHALL log received header, type, ACK, checksum, and validation result
3. WHEN ESP32_Slave receives a packet, THE ESP32_Slave SHALL log received header, type, ACK, checksum, and validation result
4. WHEN ESP32_Slave sends a packet, THE ESP32_Slave SHALL log packet header, type, ACK, and checksum
5. WHERE debug mode is enabled, THE system SHALL log complete 32-byte raw packet data in hexadecimal format

### Requirement 5

**User Story:** As a system operator, I want the SPI communication to automatically recover from transient errors, so that the system maintains reliable operation

#### Acceptance Criteria

1. WHEN STM32_Master receives ACK_FAILURE from ESP32_Slave, THE STM32_Master SHALL retransmit the previous packet up to 3 times
2. WHEN ESP32_Slave receives invalid packet, THE ESP32_Slave SHALL send ACK_FAILURE in next response
3. WHEN 5 consecutive transmission failures occur, THE STM32_Master SHALL reset SPI peripheral and reinitialize communication
4. WHEN Handshake_Signal timeout occurs (no signal for 1 second), THE STM32_Master SHALL log timeout warning
5. WHEN communication recovers after failure, THE system SHALL log recovery event with failure count

### Requirement 6

**User Story:** As a hardware engineer, I want to verify SPI signal integrity, so that I can confirm proper electrical connections

#### Acceptance Criteria

1. THE STM32_Master SHALL provide a test mode that sends known test patterns (0xAA, 0x55, 0x00, 0xFF)
2. THE ESP32_Slave SHALL provide a loopback mode that echoes received data back to master
3. WHEN test mode is activated, THE STM32_Master SHALL send 100 test packets and report success rate
4. WHEN loopback mode is activated, THE ESP32_Slave SHALL copy received packet to transmit buffer
5. THE system SHALL provide command to enable/disable test and loopback modes via UART

### Requirement 7

**User Story:** As a system designer, I want the SPI buffer management to prevent data corruption, so that packets are transmitted correctly

#### Acceptance Criteria

1. THE STM32_Master SHALL use DMA-capable memory regions for SPI buffers
2. THE ESP32_Slave SHALL use DMA-capable memory regions (MALLOC_CAP_DMA) for SPI buffers
3. WHEN preparing packet for transmission, THE system SHALL clear entire buffer before filling data
4. WHEN packet is prepared, THE system SHALL calculate and update checksum before transmission
5. THE system SHALL ensure SPI buffers are properly aligned (4-byte alignment for DMA)
