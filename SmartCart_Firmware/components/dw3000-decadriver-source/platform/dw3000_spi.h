#ifndef DW3000_SPI_H
#define DW3000_SPI_H

#include <stdint.h>

#if ESP_PLATFORM
#include <sdkconfig.h>
#endif

#ifndef CONFIG_DW3000_SPI_TRACE
#define CONFIG_DW3000_SPI_TRACE 0
#endif

int dw3000_spi_init(void);
int dw3000_spi_init_radio(uint8_t radio_id, int chip_select_gpio);
void dw3000_spi_fini(void);
void dw3000_spi_fini_radio(uint8_t radio_id);
void dw3000_spi_wakeup(void);
void dw3000_spi_speed_slow(void);
void dw3000_spi_speed_fast(void);
void dw3000_spi_speed_slow_radio(uint8_t radio_id);
void dw3000_spi_speed_fast_radio(uint8_t radio_id);
int32_t dw3000_spi_read(uint16_t headerLength, uint8_t* headerBuffer,
					uint16_t readLength, uint8_t* readBuffer);
int32_t dw3000_spi_write(uint16_t headerLength, const uint8_t* headerBuffer,
					 uint16_t bodyLength, const uint8_t* bodyBuffer);
int32_t dw3000_spi_write_crc(uint16_t headerLength, const uint8_t* headerBuffer,
						 uint16_t bodyLength, const uint8_t* bodyBuffer,
						 uint8_t crc8);
int32_t dw3000_spi_read_radio(uint8_t radio_id, uint16_t headerLength,
							  uint8_t* headerBuffer, uint16_t readLength,
							  uint8_t* readBuffer);
int32_t dw3000_spi_write_radio(uint8_t radio_id, uint16_t headerLength,
							   const uint8_t* headerBuffer, uint16_t bodyLength,
							   const uint8_t* bodyBuffer);

void dw3000_spi_trace_output(void);

#endif
