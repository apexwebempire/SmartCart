#include <driver/spi_master.h>
#include <string.h>

#include "deca_device_api.h"
#include "dw3000_spi.h"
#include "log.h"

/* This file implements the SPI functions used by deca_port.c*/

#define DW3000_SPI_HOST SPI2_HOST
#define DW3000_SPI_RADIO_COUNT 2

static const char* LOG_TAG = "DW3000";
static spi_device_handle_t dw_spi[DW3000_SPI_RADIO_COUNT];

static spi_device_interface_config_t dw_cfg[DW3000_SPI_RADIO_COUNT] = {
	{ .clock_speed_hz = 2000000, .mode = 0, .spics_io_num = -1, .queue_size = 1 },
	{ .clock_speed_hz = 2000000, .mode = 0, .spics_io_num = -1, .queue_size = 1 },
};

#if CONFIG_DW3000_SPI_TRACE
void dw3000_spi_trace_in(bool rw, const uint8_t* headerBuffer,
						 uint16_t headerLength, const uint8_t* bodyBuffer,
						 uint16_t bodyLength);
#endif

int dw3000_spi_init(void)
{
	return dw3000_spi_init_radio(0, CONFIG_DW3000_SPI_CS);
}

int dw3000_spi_init_radio(uint8_t radio_id, int chip_select_gpio)
{
	if (radio_id >= DW3000_SPI_RADIO_COUNT || chip_select_gpio < 0) {
		return ESP_ERR_INVALID_ARG;
	}
	if (dw_spi[radio_id] != NULL) {
		return ESP_ERR_INVALID_STATE;
	}

	LOG_INF("SPI Init radio %u CS:%d", (unsigned)radio_id, chip_select_gpio);

	/* SPI2 is initialized by SmartCart's shared SPI bus manager. */

	// Add a device to the bus
	dw_cfg[radio_id].spics_io_num = chip_select_gpio;
	return spi_bus_add_device(DW3000_SPI_HOST, &dw_cfg[radio_id], &dw_spi[radio_id]);
}

static int dw3000_spi_speed_set(uint8_t radio_id, int hz)
{
	if (radio_id >= DW3000_SPI_RADIO_COUNT || dw_spi[radio_id] == NULL) {
		return ESP_ERR_INVALID_STATE;
	}
	spi_bus_remove_device(dw_spi[radio_id]);

	dw_cfg[radio_id].clock_speed_hz = hz;

	int rc = spi_bus_add_device(DW3000_SPI_HOST, &dw_cfg[radio_id], &dw_spi[radio_id]);
	if (rc) {
		LOG_ERR("Set SPI speed error %x", rc);
	}
	return rc;
}

void dw3000_spi_speed_slow(void)
{
	dw3000_spi_speed_slow_radio(0);
}

void dw3000_spi_speed_fast(void)
{
	dw3000_spi_speed_fast_radio(0);
}

void dw3000_spi_speed_slow_radio(uint8_t radio_id)
{
	dw3000_spi_speed_set(radio_id, 2000000);
}

void dw3000_spi_speed_fast_radio(uint8_t radio_id)
{
	if (CONFIG_DW3000_SPI_MAX_MHZ > 26) {
		LOG_WARN("SPI speed of %d MHz may be too fast",
				 CONFIG_DW3000_SPI_MAX_MHZ);
	}
	dw3000_spi_speed_set(radio_id, CONFIG_DW3000_SPI_MAX_MHZ * 1000000);
}

void dw3000_spi_fini(void)
{
	dw3000_spi_fini_radio(0);
}

void dw3000_spi_fini_radio(uint8_t radio_id)
{
	if (radio_id < DW3000_SPI_RADIO_COUNT && dw_spi[radio_id] != NULL) {
		spi_bus_remove_device(dw_spi[radio_id]);
		dw_spi[radio_id] = NULL;
	}
}

int32_t dw3000_spi_write_crc(uint16_t headerLength, const uint8_t* headerBuffer,
							 uint16_t bodyLength, const uint8_t* bodyBuffer,
							 uint8_t crc8)
{
	LOG_ERR("WRITE WITH CRC NOT IMPLEMENTED!");
	return DWT_ERROR;
}

int32_t dw3000_spi_write(uint16_t headerLength, const uint8_t* headerBuffer,
						 uint16_t bodyLength, const uint8_t* bodyBuffer)
{
	return dw3000_spi_write_radio(0, headerLength, headerBuffer, bodyLength, bodyBuffer);
}

int32_t dw3000_spi_write_radio(uint8_t radio_id, uint16_t headerLength,
							   const uint8_t* headerBuffer, uint16_t bodyLength,
							   const uint8_t* bodyBuffer)
{
	if (radio_id >= DW3000_SPI_RADIO_COUNT || dw_spi[radio_id] == NULL) {
		return DWT_ERROR;
	}
	decaIrqStatus_t stat = decamutexon();

#if CONFIG_DW3000_SPI_TRACE
	dw3000_spi_trace_in(false, headerBuffer, headerLength, bodyBuffer,
						bodyLength);
#endif

#if 1
	if (headerLength + bodyLength > 100) {
		LOG_ERR("TX buffer too small");
		decamutexoff(stat);
		return ESP_ERR_INVALID_SIZE;
	}

	static uint8_t txbuf[100];
	memcpy(txbuf, headerBuffer, headerLength);
	memcpy(txbuf + headerLength, bodyBuffer, bodyLength);

	spi_transaction_t th = {
		.length = headerLength * 8 + bodyLength * 8,
		.tx_buffer = txbuf,
	};

	esp_err_t ret = spi_device_polling_transmit(dw_spi[radio_id], &th);
	if (ret != ESP_OK) {
		LOG_ERR("SPI ERR");
	}

#else

	// TODO, this would be nice because we don't have to copy the data, but it
	// results in the wrong data transmitted

	spi_device_acquire_bus(dw_spi[radio_id], portMAX_DELAY);

	spi_transaction_t th = {
		.flags = SPI_TRANS_CS_KEEP_ACTIVE,
		.length = headerLength * 8,
		.tx_buffer = headerBuffer,
	};

	esp_err_t ret = spi_device_polling_transmit(dw_spi[radio_id], &th);
	if (ret != ESP_OK) {
		goto exit;
	}

	if (bodyLength > 0) {
		spi_transaction_t tb = {
			.length = bodyLength * 8,
			.tx_buffer = bodyBuffer,
		};

		ret = spi_device_polling_transmit(dw_spi[radio_id], &tb);
	}

exit:
	spi_device_release_bus(dw_spi[radio_id]);
#endif

	decamutexoff(stat);
	return ret == ESP_OK ? DWT_SUCCESS : DWT_ERROR;
}

int32_t dw3000_spi_read(uint16_t headerLength, uint8_t* headerBuffer,
						uint16_t readLength, uint8_t* readBuffer)
{
	return dw3000_spi_read_radio(0, headerLength, headerBuffer, readLength, readBuffer);
}

int32_t dw3000_spi_read_radio(uint8_t radio_id, uint16_t headerLength,
							  uint8_t* headerBuffer, uint16_t readLength,
							  uint8_t* readBuffer)
{
	if (radio_id >= DW3000_SPI_RADIO_COUNT || dw_spi[radio_id] == NULL) {
		return DWT_ERROR;
	}
	decaIrqStatus_t stat = decamutexon();
	spi_device_acquire_bus(dw_spi[radio_id], portMAX_DELAY);

	spi_transaction_t hdr = {
		.flags = SPI_TRANS_CS_KEEP_ACTIVE,
		.length = headerLength * 8,
		.tx_buffer = headerBuffer,
	};

	esp_err_t ret = spi_device_polling_transmit(dw_spi[radio_id], &hdr);
	if (ret != ESP_OK) {
		goto exit;
	}

	spi_transaction_t bdy = {
		.length = readLength * 8,
		.tx_buffer = NULL,
		.rxlength = readLength * 8,
		.rx_buffer = readBuffer,
	};

	ret = spi_device_polling_transmit(dw_spi[radio_id], &bdy);
	if (ret != ESP_OK) {
		goto exit;
	}

#if CONFIG_DW3000_SPI_TRACE
	dw3000_spi_trace_in(true, headerBuffer, headerLength, readBuffer,
						readLength);
#endif

exit:
	spi_device_release_bus(dw_spi[radio_id]);
	decamutexoff(stat);
	return ret == ESP_OK ? DWT_SUCCESS : DWT_ERROR;
}
