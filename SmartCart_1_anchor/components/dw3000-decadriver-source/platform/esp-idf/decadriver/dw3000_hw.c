
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "deca_device_api.h"
#include "dw3000_hw.h"
#include "dw3000_spi.h"
#include "log.h"

static const char* LOG_TAG = "DW3000";
static bool dw3000_interrupt_enabled[2];
static dw3000_irq_notify_t dw3000_irq_notifier;

int dw3000_hw_init(void)
{
	LOG_INF("HW Init (RESET:%d WAKEUP:%d IRQ:%d)", CONFIG_DW3000_GPIO_RESET,
			CONFIG_DW3000_GPIO_WAKEUP, CONFIG_DW3000_GPIO_IRQ);

	/*
	 * RESET: output low, open drain, no pull-up
	 * normally used as input to see when DW3000 is ready
	 */
#if CONFIG_DW3000_GPIO_RESET != -1
	gpio_config_t io_conf_reset = {
		.mode = GPIO_MODE_INPUT,
		.pin_bit_mask = (uint64_t)1 << CONFIG_DW3000_GPIO_RESET,
	};
	gpio_config(&io_conf_reset);

	/* check reset state */
	int timeout = 1000;
	while (!gpio_get_level(CONFIG_DW3000_GPIO_RESET) && --timeout > 0) {
		vTaskDelay(1);
	}
	if (timeout <= 0) {
		LOG_ERR("did not come out of reset");
		return ESP_ERR_TIMEOUT;
	}
#endif

	/*
	 * WAKEUP: output high
	 */
#if CONFIG_DW3000_GPIO_WAKEUP != -1
	gpio_config_t io_conf_wakeup = {
		.mode = GPIO_MODE_OUTPUT,
		.pin_bit_mask = (uint64_t)1 << CONFIG_DW3000_GPIO_WAKEUP,
	};
	gpio_config(&io_conf_wakeup);
	gpio_set_level(CONFIG_DW3000_GPIO_WAKEUP, 0);
#endif

	return dw3000_spi_init();
}

int dw3000_hw_init_radio2(void)
{
#if CONFIG_DW3000_SPI_CS2 == -1
	LOG_ERR("Second DW3000 CS pin is not defined");
	return ESP_ERR_NOT_SUPPORTED;
#else
	LOG_INF("HW Init radio 2 (CS:%d)", CONFIG_DW3000_SPI_CS2);
	return dw3000_spi_init_radio(1, CONFIG_DW3000_SPI_CS2);
#endif
}

void dw3000_hw_fini_radio2(void)
{
	#if CONFIG_DW3000_GPIO_IRQ2 != -1
	if (dw3000_interrupt_enabled[1]) {
		gpio_intr_disable(CONFIG_DW3000_GPIO_IRQ2);
		dw3000_interrupt_enabled[1] = false;
	}
	gpio_isr_handler_remove(CONFIG_DW3000_GPIO_IRQ2);
	#endif
	dw3000_spi_fini_radio(1);
}

void dw3000_hw_set_irq_notifier(dw3000_irq_notify_t notifier)
{
	dw3000_irq_notifier = notifier;
}

void dw3000_hw_process_irq(uint8_t radio_id)
{
	if (radio_id > 1) return;
	struct dwchip_s* previous = dw3000_radio_select(radio_id);
	int irq_gpio = radio_id == 0 ? CONFIG_DW3000_GPIO_IRQ : CONFIG_DW3000_GPIO_IRQ2;
	while (gpio_get_level(irq_gpio)) {
		dwt_isr();
	}
	dw3000_radio_restore(previous);
}

static void dw3000_gpio_isr(void* args)
{
	uint8_t radio_id = (uint8_t)(uintptr_t)args;
	if (dw3000_irq_notifier != NULL) {
		dw3000_irq_notifier(radio_id);
	} else {
		dw3000_hw_process_irq(radio_id);
	}
}

int dw3000_hw_init_interrupt(void)
{
#if CONFIG_DW3000_GPIO_IRQ == -1
	LOG_ERR("IRQ pin is not defined");
	return ESP_ERR_NOT_SUPPORTED;
#else
	gpio_config_t io_conf = {
		.intr_type = GPIO_INTR_POSEDGE,
		.pin_bit_mask = (uint64_t)1 << CONFIG_DW3000_GPIO_IRQ,
		.mode = GPIO_MODE_INPUT,
	};
	gpio_config(&io_conf);

	gpio_install_isr_service(0);
	int err = gpio_isr_handler_add(CONFIG_DW3000_GPIO_IRQ, dw3000_gpio_isr, (void*)0);
	if (err == ESP_OK) dw3000_interrupt_enabled[0] = true;
	return err;
#endif
}

int dw3000_hw_init_interrupt_radio2(void)
{
#if CONFIG_DW3000_GPIO_IRQ2 == -1
	LOG_ERR("Second IRQ pin is not defined");
	return ESP_ERR_NOT_SUPPORTED;
#else
	gpio_config_t io_conf = {
		.intr_type = GPIO_INTR_POSEDGE,
		.pin_bit_mask = (uint64_t)1 << CONFIG_DW3000_GPIO_IRQ2,
		.mode = GPIO_MODE_INPUT,
	};
	int err = gpio_config(&io_conf);
	if (err != ESP_OK) return err;

	err = gpio_install_isr_service(0);
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
	err = gpio_isr_handler_add(CONFIG_DW3000_GPIO_IRQ2, dw3000_gpio_isr, (void*)1);
	if (err == ESP_OK) dw3000_interrupt_enabled[1] = true;
	return err;
#endif
}

void dw3000_hw_interrupt_enable(void)
{
#if CONFIG_DW3000_GPIO_IRQ != -1
	gpio_intr_enable(CONFIG_DW3000_GPIO_IRQ);
	dw3000_interrupt_enabled[0] = true;
#endif
}

void dw3000_hw_interrupt_disable(void)
{
#if CONFIG_DW3000_GPIO_IRQ != -1
	gpio_intr_disable(CONFIG_DW3000_GPIO_IRQ);
	dw3000_interrupt_enabled[0] = false;
#endif
}

bool dw3000_hw_interrupt_is_enabled(void)
{
	return dw3000_interrupt_enabled[0];
}

void dw3000_hw_interrupt_enable_radio2(void)
{
#if CONFIG_DW3000_GPIO_IRQ2 != -1
	gpio_intr_enable(CONFIG_DW3000_GPIO_IRQ2);
	dw3000_interrupt_enabled[1] = true;
#endif
}

void dw3000_hw_interrupt_disable_radio2(void)
{
#if CONFIG_DW3000_GPIO_IRQ2 != -1
	gpio_intr_disable(CONFIG_DW3000_GPIO_IRQ2);
	dw3000_interrupt_enabled[1] = false;
#endif
}

bool dw3000_hw_interrupt_radio2_is_enabled(void)
{
	return dw3000_interrupt_enabled[1];
}

void dw3000_hw_fini(void)
{
	LOG_INF("HW fini");

#if CONFIG_DW3000_GPIO_IRQ != -1
	if (dw3000_interrupt_enabled[0]) {
		gpio_intr_disable(CONFIG_DW3000_GPIO_IRQ);
		dw3000_interrupt_enabled[0] = false;
	}
	gpio_isr_handler_remove(CONFIG_DW3000_GPIO_IRQ);
#endif

	dw3000_spi_fini();
}

void dw3000_hw_reset(void)
{
#if CONFIG_DW3000_GPIO_RESET == -1
	LOG_ERR("Reset pin is not defined");
#else
	LOG_INF("HW reset");
	gpio_set_direction(CONFIG_DW3000_GPIO_RESET, GPIO_MODE_OUTPUT);
	gpio_set_level(CONFIG_DW3000_GPIO_RESET, 0);
	vTaskDelay(1); // 10 us?
	gpio_set_level(CONFIG_DW3000_GPIO_RESET, 1);
	vTaskDelay(2); // From sample platform code
	gpio_set_direction(CONFIG_DW3000_GPIO_RESET, GPIO_MODE_INPUT);
#endif
}

/** wakeup either using the WAKEUP pin or SPI CS */
void dw3000_hw_wakeup(void)
{
#if CONFIG_DW3000_GPIO_WAKEUP != -1
	/* Use WAKEUP pin if available */
	LOG_INF("WAKEUP PIN");
	gpio_set_level(CONFIG_DW3000_GPIO_WAKEUP, 1);
	vTaskDelay(1); // 500 usec
	gpio_set_level(CONFIG_DW3000_GPIO_WAKEUP, 0);
#else
	/* Use SPI CS pin */
	LOG_INF("WAKEUP CS");
	// TODO: set from SPI to GPIO output
	gpio_set_level(CONFIG_DW3000_SPI_CS, 0);
	vTaskDelay(1); // 500 usec
	gpio_set_level(CONFIG_DW3000_SPI_CS, 1);
#endif
	vTaskDelay(1);
}

void dw3000_hw_wakeup_radio2(void)
{
#if CONFIG_DW3000_SPI_CS2 != -1
	LOG_INF("WAKEUP radio 2 via CS");
	gpio_set_level(CONFIG_DW3000_SPI_CS2, 0);
	vTaskDelay(1);
	gpio_set_level(CONFIG_DW3000_SPI_CS2, 1);
	vTaskDelay(1);
#else
	LOG_ERR("Second DW3000 CS pin is not defined");
#endif
}

/** set WAKEUP pin low if available */
void dw3000_hw_wakeup_pin_low(void)
{
#if CONFIG_DW3000_GPIO_WAKEUP != -1
	gpio_set_level(CONFIG_DW3000_GPIO_WAKEUP, 0);
#endif
}
