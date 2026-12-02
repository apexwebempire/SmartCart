/*
 * dw3000.h (ESP-IDF replacement for the Arduino umbrella header)
 *
 * dw3000_device_api.cpp does #include "dw3000.h". The original pulled in <Arduino.h>; this one
 * pulls in the ESP-IDF port instead. The verbatim driver in main/dw3000/ does NOT ship its own
 * dw3000.h, so the compiler resolves the include to this file via the "hal" include dir.
 */

#pragma once

#ifndef MAIN_H_
#define MAIN_H_

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "dw3000_uart.h"
#include "dw3000_port.h"
#include "dw3000_device_api.h"

#ifndef _BV
#define _BV(n) (1 << n)
#endif
#define __INLINE inline

#endif /* MAIN_H_ */
