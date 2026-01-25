cmake_minimum_required(VERSION 3.30)

project(wheelleg)

add_library(wheelleg INTERFACE)

target_sources(wheelleg INTERFACE
        WheelLeg.cpp
)

target_include_directories(wheelleg INTERFACE
        ./
)