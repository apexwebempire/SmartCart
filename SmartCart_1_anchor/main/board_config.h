#ifndef SMARTCART_BOARD_CONFIG_H
#define SMARTCART_BOARD_CONFIG_H

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/uart.h"

#define GM65_UART_NUM       UART_NUM_1
#define GM65_RX_PIN         GPIO_NUM_4
#define GM65_TX_PIN         GPIO_NUM_5
#define GM65_BAUD_RATE      9600

#define I2C_PORT            I2C_NUM_0
#define I2C_SDA_PIN         GPIO_NUM_16
#define I2C_SCL_PIN         GPIO_NUM_17
#define I2C_FREQUENCY_HZ    100000
#define MCP23017_ADDRESS    0x20

#define SMARTCART_SPI_HOST  SPI2_HOST
#define SPI_SCK_PIN         GPIO_NUM_18
#define SPI_MISO_PIN        GPIO_NUM_19
#define SPI_MOSI_PIN        GPIO_NUM_23
#define UWB_ANCHOR1_CS_PIN  GPIO_NUM_21
#define UWB_ANCHOR1_IRQ_PIN GPIO_NUM_34
#define UWB_CS_PIN          UWB_ANCHOR1_CS_PIN
#define UWB_IRQ_PIN         UWB_ANCHOR1_IRQ_PIN
#define UWB_RESET_CTL_PIN   GPIO_NUM_12

#define SD_CS_PIN           GPIO_NUM_15
#define US_FRONT_TRIG_BIT   1
#define US_LEFT_TRIG_BIT    2
#define US_RIGHT_TRIG_BIT   3
#define STATUS_LED1_BIT     4
#define STATUS_LED2_BIT     5
#define MCP23017_SAFE_OUTPUT_MASK 0x003F

#define US_FRONT_ECHO       GPIO_NUM_36
#define US_LEFT_ECHO        GPIO_NUM_39
#define US_RIGHT_ECHO       GPIO_NUM_13

#define MOTOR_ENA_PIN       GPIO_NUM_32
#define MOTOR_IN1_PIN       GPIO_NUM_25
#define MOTOR_IN2_PIN       GPIO_NUM_26
#define MOTOR_ENB_PIN       GPIO_NUM_33
#define MOTOR_IN3_PIN       GPIO_NUM_27
#define MOTOR_IN4_PIN       GPIO_NUM_14

#endif


