/*
 * dw3000_irq.cpp
 *
 * Rising-edge interrupt on the DW3000 IRQ pin (GPIO 34) that notifies the Core 1 UWB task.
 *
 * Edge vs level: the DW3000 IRQ output is a level (high while any enabled SYS_STATUS event is
 * pending). With edge triggering, an event that is still pending when the next one arrives does
 * not produce a new edge. The UWB task must therefore keep servicing (dwt_isr()) while
 * dw3000_irq_level() == 1 before it blocks again. That rule matters from Phase 2 on.
 */

#include "dw3000_irq.h"
#include "dw3000_board_config.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_intr_alloc.h"

static const char *TAG = "dw3000_irq";

/* Accessed from the ISR: plain statics live in DRAM, which is ISR-safe with ESP_INTR_FLAG_IRAM. */
static TaskHandle_t      s_uwb_task  = NULL;
static volatile uint32_t s_irq_count = 0;
static volatile bool     s_enabled   = false;
static bool              s_handler_added = false;

static void IRAM_ATTR dw3000_gpio_isr(void *arg)
{
    (void)arg;
    BaseType_t higher_prio_woken = pdFALSE;

    s_irq_count = s_irq_count + 1;

    TaskHandle_t task = s_uwb_task;
    if (task != NULL) {
        (void)xTaskNotifyFromISR(task, DW3000_NOTIFY_IRQ_BIT, eSetBits, &higher_prio_woken);
    }
    portYIELD_FROM_ISR(higher_prio_woken);
}

esp_err_t dw3000_irq_init(TaskHandle_t uwb_task)
{
    if (uwb_task == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xPortGetCoreID() != DW3000_UWB_CORE) {
        ESP_LOGE(TAG, "dw3000_irq_init() called on core %d; must run on core %d so the ISR lands there",
                 (int)xPortGetCoreID(), DW3000_UWB_CORE);
        return ESP_ERR_INVALID_STATE;
    }
    if (s_handler_added) {
        return ESP_ERR_INVALID_STATE;
    }

    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << DW3000_PIN_IRQ;
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;     /* GPIO 34 has no pulls anyway; DW3000 drives the line */
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_POSEDGE;
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(IRQ=%d) failed: %s", (int)DW3000_PIN_IRQ, esp_err_to_name(err));
        return err;
    }

    /* gpio_config() enables the interrupt when intr_type != DISABLE; keep it off until asked. */
    err = gpio_intr_disable(DW3000_PIN_IRQ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_intr_disable failed: %s", esp_err_to_name(err));
        return err;
    }
    s_enabled = false;

    /* Level 3 is the highest level from which FreeRTOS *FromISR APIs may be called on the ESP32. */
    err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "GPIO ISR service already installed by someone else; it may not be on core %d",
                 DW3000_UWB_CORE);
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
        return err;
    }

    s_uwb_task  = uwb_task;
    s_irq_count = 0;

    err = gpio_isr_handler_add(DW3000_PIN_IRQ, dw3000_gpio_isr, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(err));
        s_uwb_task = NULL;
        return err;
    }
    s_handler_added = true;

    ESP_LOGI(TAG, "IRQ on GPIO %d, rising edge, ISR on core %d (disabled until enabled)",
             (int)DW3000_PIN_IRQ, (int)xPortGetCoreID());
    return ESP_OK;
}

esp_err_t dw3000_irq_deinit(void)
{
    if (!s_handler_added) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = dw3000_irq_disable();
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_isr_handler_remove(DW3000_PIN_IRQ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_remove failed: %s", esp_err_to_name(err));
        return err;
    }
    s_handler_added = false;
    s_uwb_task = NULL;
    return ESP_OK;
}

esp_err_t dw3000_irq_enable(void)
{
    if (!s_handler_added) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = gpio_intr_enable(DW3000_PIN_IRQ);
    if (err == ESP_OK) {
        s_enabled = true;
    }
    return err;
}

esp_err_t dw3000_irq_disable(void)
{
    if (!s_handler_added) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = gpio_intr_disable(DW3000_PIN_IRQ);
    if (err == ESP_OK) {
        s_enabled = false;
    }
    return err;
}

bool dw3000_irq_is_enabled(void)
{
    return s_enabled;
}

int dw3000_irq_level(void)
{
    return gpio_get_level(DW3000_PIN_IRQ);
}

uint32_t dw3000_irq_get_count(void)
{
    return s_irq_count;
}
