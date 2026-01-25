cmake_minimum_required(VERSION 3.30)

project(gm3508)

add_library(gm3508 INTERFACE)

target_sources(gm3508 INTERFACE
        GM3508.cpp
)

target_include_directories(gm3508 INTERFACE
        ./
)