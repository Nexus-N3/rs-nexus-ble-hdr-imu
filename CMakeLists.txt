cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(rs_nexus_ble_imu)

target_include_directories(app PRIVATE
    include
    src/imu
    src/led
    src/util
)

target_sources(app PRIVATE
    src/main.c
    src/imu/imu.c
    src/led/status_led.c
    src/util/timebase.c
)