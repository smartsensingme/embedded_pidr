cmake_minimum_required(VERSION 3.16)

project(embedded_pidr
    VERSION 0.1.0
    DESCRIPTION "Portable C99 proportional-integral-derivative multi-resonant controller"
    LANGUAGES C
)

option(PIDR_BUILD_TESTS "Build embedded_pidr host tests and reference suites" ON)
option(PIDR_BUILD_LONG_TESTS "Enable prolonged numerical precision tests (hundreds of thousands to millions of iterations)" OFF)
option(PIDR_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer for test targets" OFF)

set(PIDR_REFERENCES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.references" CACHE PATH
    "Directory containing pinned reference repositories (esp_pid, esp_pr, esp_anti_windup)"
)

# Common C99 warning/sanitizer interface for test targets (never uses -ffast-math or -Ofast).
add_library(pidr_build_flags INTERFACE)
target_compile_features(pidr_build_flags INTERFACE c_std_99)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(pidr_build_flags INTERFACE
        -Wall
        -Wextra
        -Wpedantic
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

if(PIDR_BUILD_TESTS)
    include(CTest)
    enable_testing()
    add_subdirectory(tests)
endif()
