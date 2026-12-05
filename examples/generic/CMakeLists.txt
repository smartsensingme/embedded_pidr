# Copyright (c) 2026 Smart Sensing
# SPDX-License-Identifier: MIT
#
# Standalone CMake project demonstrating consumption of embedded_pidr
# via add_subdirectory() and embedded_pidr::embedded_pidr without .references/.

cmake_minimum_required(VERSION 3.16)
project(embedded_pidr_generic_examples LANGUAGES C CXX)

set(PIDR_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../.." "${CMAKE_CURRENT_BINARY_DIR}/embedded_pidr")

add_executable(example_pid_pure pid_pure.c)
target_link_libraries(example_pid_pure PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(example_pid_pure PRIVATE c_std_99)

add_executable(example_pr_pure pr_pure.c)
target_link_libraries(example_pr_pure PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(example_pr_pure PRIVATE c_std_99)

add_executable(example_pidr_multiresonant pidr_multiresonant.c)
target_link_libraries(example_pidr_multiresonant PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(example_pidr_multiresonant PRIVATE c_std_99)

add_executable(example_cpp_consumer cpp_consumer.cpp)
target_link_libraries(example_cpp_consumer PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(example_cpp_consumer PRIVATE cxx_std_17)
