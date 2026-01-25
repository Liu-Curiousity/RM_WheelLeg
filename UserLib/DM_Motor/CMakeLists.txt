cmake_minimum_required(VERSION 3.30)

project(dm)

add_library(dm INTERFACE)

target_sources(dm INTERFACE
        DM_Motor.cpp
)

target_include_directories(dm INTERFACE
        ./
)