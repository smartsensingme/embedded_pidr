cmake_minimum_required(VERSION 3.16)

# Use the local embedded_pidr repository as an ESP-IDF component.
set(PIDR_REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
set(EXTRA_COMPONENT_DIRS "${PIDR_REPO_ROOT}")

# Optional: include pinned original components strictly for development comparison (§13).
# Pass -DPIDR_BENCH_ENABLE_ORIGINALS=ON (and ensure .references/ is populated).
option(PIDR_BENCH_ENABLE_ORIGINALS "Include pinned .references/ components for comparison" OFF)
if(PIDR_BENCH_ENABLE_ORIGINALS)
    list(APPEND EXTRA_COMPONENT_DIRS
        "${PIDR_REPO_ROOT}/.references/esp_pid"
        "${PIDR_REPO_ROOT}/.references/esp_pr"
        "${PIDR_REPO_ROOT}/.references/esp_anti_windup"
    )
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(embedded_pidr_benchmark)
