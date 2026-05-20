cmake_minimum_required(VERSION 3.30)

project(super_cap)

add_library(super_cap INTERFACE)

target_include_directories(super_cap INTERFACE
        ./
)