cmake_minimum_required(VERSION 3.30)

project(kalman)

add_library(kalman INTERFACE)

target_sources(kalman INTERFACE
        Kalman.cpp
)

target_include_directories(kalman INTERFACE
        ./
)