
#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

/* =========================================
   SMARTCART ESP32 PIN CONFIGURATION
   Target: ESP32-WROOM-32
   Framework: ESP-IDF 5.5.6
   ========================================= */

/* Shared SPI bus */
#define PIN_SPI_MOSI       23
#define PIN_SPI_MISO       19
#define PIN_SPI_SCK        18


/* BU03 UWB modules */
#define PIN_UWB1_CS        21
#define PIN_UWB2_CS        22
#define PIN_UWB1_IRQ       34
#define PIN_UWB2_IRQ       35
#define PIN_UWB_RESET_CTRL 12

/* I2C bus - MCP23017 */
#define PIN_I2C_SDA        16
#define PIN_I2C_SCL        17

/* MCP23017 GPA ultrasonic trigger outputs */
#define MCP_PIN_US1_TRIG    1
#define MCP_PIN_US2_TRIG    2
#define MCP_PIN_US3_TRIG    3

/* Ultrasonic Echo inputs */
#define PIN_US1_ECHO       36
#define PIN_US2_ECHO       39
#define PIN_US3_ECHO       13

/* L298N motor driver */
#define PIN_MOTOR_ENA      32
#define PIN_MOTOR_ENB      33
#define PIN_MOTOR_IN1      25
#define PIN_MOTOR_IN2      26
#define PIN_MOTOR_IN3      27
#define PIN_MOTOR_IN4      14

/* GM65 barcode scanner UART */
#define PIN_GM65_RX        5
#define PIN_GM65_TX        4

/* MicroSD chip select */
#define PIN_SD_CS         15

#endif
