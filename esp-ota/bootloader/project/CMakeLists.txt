# Only the ESP-IDF second-stage bootloader is built (see ../README.md).
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp_ota_bootloader)
