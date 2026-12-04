cmake_minimum_required(VERSION 3.16)

project(embedded_pidr
    VERSION 0.1.0
    DESCRIPTION "Portable C99 proportional-integral-derivative multi-resonant controller"
    LANGUAGES C CXX
)

option(PIDR_BUILD_TESTS "Build embedded_pidr host tests and reference suites" ON)
option(PIDR_BUILD_LONG_TESTS "Enable prolonged numerical precision tests (hundreds of thousands to millions of iterations)" OFF)
option(PIDR_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer for test targets" OFF)

set(PIDR_REFERENCES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.references" CACHE PATH
    "Directory containing pinned reference repositories (esp_pid, esp_pr, esp_anti_windup)"
)

find_library(PIDR_MATH_LIB m)

# Common C99 warning/sanitizer interface (never uses -ffast-math or -Ofast).
add_library(pidr_build_flags INTERFACE)
target_compile_features(pidr_build_flags INTERFACE c_std_99)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(pidr_build_flags INTERFACE
        $<$<COMPILE_LANGUAGE:C>:-Wall>
        $<$<COMPILE_LANGUAGE:C>:-Wextra>
        $<$<COMPILE_LANGUAGE:C>:-Wpedantic>
    )
    if(PIDR_ENABLE_SANITIZERS)
        target_compile_options(pidr_build_flags INTERFACE
            -fsanitize=address,undefined
            -fno-omit-frame-pointer
            -g
        )
        target_link_options(pidr_build_flags INTERFACE
            -fsanitize=address,undefined
        )
    endif()
endif()

# Portable C99 production library (Phase 6B: lifecycle, prepare, diagnostics, PID, resonator, anti-windup)
add_library(embedded_pidr STATIC
    src/pidr_prepare.c
    src/pidr_lifecycle.c
    src/pidr_diagnostics.c
    src/pidr_pid_core.c
    src/pidr_resonator_core.c
    src/pidr_anti_windup.c
    src/pidr_update.c
)
add_library(embedded_pidr::embedded_pidr ALIAS embedded_pidr)
target_include_directories(embedded_pidr PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(embedded_pidr PRIVATE pidr_build_flags)
if(PIDR_MATH_LIB)
    target_link_libraries(embedded_pidr PRIVATE ${PIDR_MATH_LIB})
endif()

if(PIDR_BUILD_TESTS)
    include(CTest)
    enable_testing()
    add_subdirectory(tests)
endif()
