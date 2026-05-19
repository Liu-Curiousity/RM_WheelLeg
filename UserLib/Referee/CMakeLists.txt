cmake_minimum_required(VERSION 3.30)

project(referee)

add_library(referee INTERFACE)

target_sources(kalman INTERFACE
        dev_referee.c
        dev_referee_ui.c
        infantry_ui.c
        Uart/bsp_uart.c
        Crc/alg_crc.c
)

target_include_directories(referee INTERFACE
        ./
        ./Uart
        ./Crc
)