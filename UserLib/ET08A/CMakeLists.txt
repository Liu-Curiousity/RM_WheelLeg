cmake_minimum_required(VERSION 3.30)

project(ET08A)

add_library(ET08A INTERFACE)

target_sources(ET08A INTERFACE
        ET08A.cpp
)

target_include_directories(ET08A INTERFACE
        ./
)