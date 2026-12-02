cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../SmartCart_Firmware/components/dw3000-decadriver-source/platform/esp-idf"
    "${CMAKE_CURRENT_LIST_DIR}/../SmartCart_Firmware/components/libdeca")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(SmartCart_Tag_Firmware)
