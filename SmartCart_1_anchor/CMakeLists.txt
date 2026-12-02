cmake_minimum_required(VERSION 3.16)
# decadriver: old duplicate DW3000 driver. smartcart_ble_oob: old JSON BLE service, replaced by
# main/uwb_fira/ble_oob (reference CD170001 protocol). Both folders are kept but not built.
set(EXCLUDE_COMPONENTS decadriver smartcart_ble_oob)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(smartcart_1_anchor)
