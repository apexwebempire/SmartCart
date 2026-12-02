#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <rom/ets_sys.h>

#include "deca_version.h"
#ifdef DW3000_DRIVER_VERSION // == 0x040000
#include "deca_device_api.h"
#else
#include "deca_device_api.h"
#include "deca_interface.h"
#endif

#include "dw3000_hw.h"
#include "dw3000_spi.h"

/* This file implements the functions required by decadriver */

static portMUX_TYPE dw3000_mutex = portMUX_INITIALIZER_UNLOCKED;

void wakeup_device_with_io(void)
{
	/* this would only be used if you use the dwt_wakeup_ic() API, but it's
	 * easier to directly call our own dw3000_hw_wakeup() function */
	dw3000_hw_wakeup();
}

decaIrqStatus_t decamutexon(void)
{
	portENTER_CRITICAL(&dw3000_mutex);
	return 0;
}

void decamutexoff(decaIrqStatus_t s)
{
	portEXIT_CRITICAL(&dw3000_mutex);
}

void deca_sleep(unsigned int time_ms)
{
	vTaskDelay(pdMS_TO_TICKS(time_ms));
}

void deca_usleep(unsigned long time_us)
{
	ets_delay_us(time_us);
}

#ifdef DW3000_DRIVER_VERSION // == 0x040000

int readfromspi(uint16_t headerLength, uint8_t* headerBuffer,
				uint16_t readLength, uint8_t* readBuffer)
{
	return dw3000_spi_read(headerLength, headerBuffer, readLength, readBuffer);
}

int writetospi(uint16_t headerLength, const uint8_t* headerBuffer,
			   uint16_t bodyLength, const uint8_t* bodyBuffer)
{
	return dw3000_spi_write(headerLength, headerBuffer, bodyLength, bodyBuffer);
}

int writetospiwithcrc(uint16_t headerLength, const uint8_t* headerBuffer,
					  uint16_t bodyLength, const uint8_t* bodyBuffer,
					  uint8_t crc8)
{
	return dw3000_spi_write_crc(headerLength, headerBuffer, bodyLength,
								bodyBuffer, crc8);
}

#elif DRIVER_VERSION_HEX >= 0x080202

static struct dwchip_s dw3000_radio_contexts[2];
static uint8_t dw3000_active_radio_id;

static int32_t dw3000_spi0_read(uint16_t hlen, uint8_t* header, uint16_t rlen, uint8_t* data)
{
	return dw3000_spi_read_radio(0, hlen, header, rlen, data);
}

static int32_t dw3000_spi0_write(uint16_t hlen, const uint8_t* header, uint16_t blen, const uint8_t* body)
{
	return dw3000_spi_write_radio(0, hlen, header, blen, body);
}

static int32_t dw3000_spi1_read(uint16_t hlen, uint8_t* header, uint16_t rlen, uint8_t* data)
{
	return dw3000_spi_read_radio(1, hlen, header, rlen, data);
}

static int32_t dw3000_spi1_write(uint16_t hlen, const uint8_t* header, uint16_t blen, const uint8_t* body)
{
	return dw3000_spi_write_radio(1, hlen, header, blen, body);
}

static void dw3000_spi0_slow(void) { dw3000_spi_speed_slow_radio(0); }
static void dw3000_spi0_fast(void) { dw3000_spi_speed_fast_radio(0); }
static void dw3000_spi1_slow(void) { dw3000_spi_speed_slow_radio(1); }
static void dw3000_spi1_fast(void) { dw3000_spi_speed_fast_radio(1); }

static const struct dwt_spi_s dw3000_spi_fct[2] = {
	{
		.readfromspi = dw3000_spi0_read,
		.writetospi = dw3000_spi0_write,
		.writetospiwithcrc = dw3000_spi_write_crc,
		.setslowrate = dw3000_spi0_slow,
		.setfastrate = dw3000_spi0_fast,
	},
	{
		.readfromspi = dw3000_spi1_read,
		.writetospi = dw3000_spi1_write,
		.writetospiwithcrc = dw3000_spi_write_crc,
		.setslowrate = dw3000_spi1_slow,
		.setfastrate = dw3000_spi1_fast,
	},
};

#if CONFIG_DW3000_CHIP_DW3000
extern const struct dwt_driver_s dw3000_driver;
#elif CONFIG_DW3000_CHIP_DW3720
extern const struct dwt_driver_s dw3720_driver;
#endif

const struct dwt_driver_s* tmp_ptr[] = {
#if CONFIG_DW3000_CHIP_DW3000
	&dw3000_driver,
#elif CONFIG_DW3000_CHIP_DW3720
	&dw3720_driver
#endif
};

const struct dwt_probe_s dw3000_probe_interf = {
	.dw = &dw3000_radio_contexts[0],
	.spi = (void*)&dw3000_spi_fct[0],
	.wakeup_device_with_io = dw3000_hw_wakeup,
	.driver_list = (struct dwt_driver_s**)tmp_ptr,
	.dw_driver_num = 1,
};

const struct dwt_probe_s dw3000_probe_interf_radio2 = {
	.dw = &dw3000_radio_contexts[1],
	.spi = (void*)&dw3000_spi_fct[1],
	.wakeup_device_with_io = dw3000_hw_wakeup_radio2,
	.driver_list = (struct dwt_driver_s**)tmp_ptr,
	.dw_driver_num = 1,
};

int dw3000_probe_radio(uint8_t radio_id)
{
	if (radio_id > 1) return DWT_ERROR;
	struct dwchip_s* previous = dw3000_radio_select(radio_id);
	const struct dwt_probe_s* probe = radio_id == 0
		? &dw3000_probe_interf : &dw3000_probe_interf_radio2;
	int ret = dwt_probe((struct dwt_probe_s*)probe);
	dw3000_radio_restore(previous);
	return ret;
}

struct dwchip_s* dw3000_radio_select(uint8_t radio_id)
{
	if (radio_id > 1) return NULL;
	dw3000_active_radio_id = radio_id;
	return dwt_update_dw(&dw3000_radio_contexts[radio_id]);
}

void dw3000_radio_restore(struct dwchip_s* previous)
{
	dwt_update_dw(previous);
	dw3000_active_radio_id = previous == &dw3000_radio_contexts[1] ? 1 : 0;
}

uint8_t dw3000_radio_current_id(void)
{
	return dw3000_active_radio_id;
}

#endif
