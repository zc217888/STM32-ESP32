# Implementation Plan

- [ ] 1. Fix ESP32 SPI slave configuration (Critical)
  - Modify `slave/SPITEST.ino` to correct SPI mode from 1 to 0
  - Change buffer allocation from MALLOC_CAP_INTERNAL to MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
  - Add buffer alignment verification (4-byte alignment check)
  - Verify SPI configuration matches protocol specification (mode=0, MSB first)
  - _Requirements: 2.1, 2.2, 7.2, 7.5_

- [ ] 2. Add timing delays to STM32 SPI master (Critical)
  - Add 5ms delay after handshake signal detection before CS assertion
  - Keep existing 2ms delay after CS assertion before SPI transaction
  - Add 1ms delay after SPI transaction before CS deassertion
  - Add handshake timeout detection (1 second) with warning log
  - _Requirements: 1.1, 1.2, 1.3, 1.4_

- [ ] 3. Implement enhanced packet validation (High Priority)
  - Create `Protocol_ValidatePacketEx()` function with detailed error reporting
  - Define `ValidationError_t` enum for specific error types
  - Modify validation to return error type and generate descriptive error messages
  - Update both STM32 and ESP32 code to use enhanced validation
  - _Requirements: 3.1, 3.2, 3.3, 3.4, 3.5_

- [ ] 4. Add debug logging system (High Priority)
  - Define log level macros (ERROR, WARN, INFO, DEBUG) for STM32
  - Define log level macros (ERROR, WARN, INFO, DEBUG) for ESP32
  - Add logging for packet transmission (header, type, ACK, checksum, first 8 bytes)
  - Add logging for packet reception with validation results
  - Add conditional logging for full 32-byte raw packet data (DEBUG level only)
  - _Requirements: 4.1, 4.2, 4.3, 4.4, 4.5_

- [ ] 5. Implement retry mechanism for STM32 (High Priority)
  - Add retry counter and last packet buffer to STM32 task
  - Implement retransmission logic when ACK_FAILURE is received (max 3 retries)
  - Add retry count logging
  - Reset retry counter on successful transmission
  - _Requirements: 5.1, 5.2_

- [ ] 6. Implement error recovery for persistent failures (High Priority)
  - Add consecutive failure counter to STM32 task
  - Implement SPI peripheral reset when 5 consecutive failures occur
  - Add recovery event logging with failure count
  - Reset statistics after recovery
  - _Requirements: 5.3, 5.5_

- [ ] 7. Add SPI statistics tracking (Medium Priority)
  - Define `SPI_Statistics_t` structure for both STM32 and ESP32
  - Track transaction counts, error counts by type, success rate
  - Add UART command to display statistics (e.g., "spi_stats")
  - Update statistics on each transaction
  - _Requirements: 5.5_

- [ ]* 8. Implement test mode for STM32 (Medium Priority)
  - Add test pattern generation function (0xAA, 0x55, 0x00, 0xFF)
  - Add UART command to enable/disable test mode (e.g., "spi_test <pattern>")
  - Implement test sequence: send 100 packets and report success rate
  - Add test results logging
  - _Requirements: 6.1, 6.3, 6.5_

- [ ]* 9. Implement loopback mode for ESP32 (Medium Priority)
  - Add loopback mode flag to ESP32 code
  - Implement packet echo logic (copy RX to TX buffer)
  - Add UART command to enable/disable loopback mode
  - Add loopback status indication in logs
  - _Requirements: 6.2, 6.4, 6.5_

- [ ]* 10. Add configuration system (Low Priority)
  - Define `SPI_Config_t` structure for configurable parameters
  - Add UART commands to modify configuration (debug level, timeouts, thresholds)
  - Save configuration to EEPROM on STM32
  - Load configuration on startup
  - _Requirements: 4.5, 5.1, 5.3, 5.4_

- [ ]* 11. Verify SPI signal integrity with oscilloscope (Low Priority)
  - Measure handshake to CS delay (target: ~5ms)
  - Measure CS to SPI clock start delay (target: ~2ms)
  - Measure SPI clock end to CS release delay (target: ~1ms)
  - Verify SPI clock frequency (target: 2MHz)
  - Verify SPI mode signals (CPOL=0, CPHA=0)
  - Document measurements and compare with design specifications
  - _Requirements: 1.1, 1.2, 1.3, 2.1, 2.3_

- [ ]* 12. Perform long-term stress testing (Low Priority)
  - Run continuous transmission for 24 hours
  - Monitor error rate and log all failures
  - Verify automatic recovery from transient errors
  - Check for memory leaks or resource exhaustion
  - Generate test report with statistics
  - _Requirements: 5.1, 5.2, 5.3, 5.5_
