# BeanOS telemetry dongle (FSD 13.2, B28): a small ESP-IDF app for an
# ESP32-S3 or ESP32-C3 board with native USB. It receives the SkyBean's
# ESP-NOW telemetry frames on the configured channel and bridges every good
# frame to the laptop as one line over USB-CDC.
#
# Build with IDF 6.0.1 (the same install as the craft firmware):
#   . $IDF_PATH/export.sh
#   idf.py -B build_s3 set-target esp32s3 && idf.py -B build_s3 build
#   idf.py -B build_c3 set-target esp32c3 && idf.py -B build_c3 build
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(bean_telemetry_dongle)