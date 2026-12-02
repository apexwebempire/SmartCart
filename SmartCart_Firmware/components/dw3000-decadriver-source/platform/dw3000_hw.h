#ifndef DW3000_HW_H
#define DW3000_HW_H

#include <stdbool.h>
#include <stdint.h>

struct dwchip_s;
typedef void (*dw3000_irq_notify_t)(uint8_t radio_id);

int dw3000_hw_init(void);
int dw3000_hw_init_radio2(void);
void dw3000_hw_fini_radio2(void);
int dw3000_hw_init_interrupt(void);
/* Install the second radio's IRQ route after its MAC/TWR state is configured. */
int dw3000_hw_init_interrupt_radio2(void);
void dw3000_hw_fini(void);
void dw3000_hw_reset(void);
void dw3000_hw_wakeup(void);
void dw3000_hw_wakeup_radio2(void);
void dw3000_hw_wakeup_pin_low(void);
int dw3000_probe_radio(uint8_t radio_id);
struct dwchip_s *dw3000_radio_select(uint8_t radio_id);
void dw3000_radio_restore(struct dwchip_s *previous);
uint8_t dw3000_radio_current_id(void);
void dw3000_hw_set_irq_notifier(dw3000_irq_notify_t notifier);
void dw3000_hw_process_irq(uint8_t radio_id);
void dw3000_hw_interrupt_enable(void);
void dw3000_hw_interrupt_disable(void);
bool dw3000_hw_interrupt_is_enabled(void);
void dw3000_hw_interrupt_enable_radio2(void);
void dw3000_hw_interrupt_disable_radio2(void);
bool dw3000_hw_interrupt_radio2_is_enabled(void);

#endif
