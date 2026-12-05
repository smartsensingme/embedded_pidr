set(BENCH_COMMON_DIR "${CMAKE_CURRENT_LIST_DIR}/../../common")

set(BENCH_SRCS
    "main.c"
    "${BENCH_COMMON_DIR}/pidr_bench_stats.c"
    "${BENCH_COMMON_DIR}/pidr_bench_cases.c"
    "${BENCH_COMMON_DIR}/pidr_bench_validation.c"
)

if(PIDR_BENCH_ENABLE_ORIGINALS)
    list(APPEND BENCH_SRCS "${BENCH_COMMON_DIR}/pidr_bench_orig_compare.c")
endif()

idf_component_register(
    SRCS ${BENCH_SRCS}
    INCLUDE_DIRS "${BENCH_COMMON_DIR}"
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

    if(PIDR_BENCH_ENABLE_ORIGINALS)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_HAS_ORIGINALS=1)
    else()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_HAS_ORIGINALS=0)
    endif()

    if(CONFIG_PIDR_BENCH_FORCE_O3)
        idf_build_set_property(COMPILE_OPTIONS "-O3" APPEND)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_OPT_STR="-O3")
    elseif(CONFIG_COMPILER_OPTIMIZATION_PERF)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_OPT_STR="-O2")
    elseif(CONFIG_COMPILER_OPTIMIZATION_SIZE)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_OPT_STR="-Os")
    else()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE PIDR_BENCH_OPT_STR="-Og")
    endif()

    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        PIDR_BENCH_IDF_TARGET="${IDF_TARGET}"
        PIDR_BENCH_IDF_VER="${IDF_VER}"
        PIDR_BENCH_COMPILER_STR="${CMAKE_C_COMPILER_ID}_${CMAKE_C_COMPILER_VERSION}"
    )
endif()
