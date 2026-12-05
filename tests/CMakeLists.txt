# Phase 1 test infrastructure:
#   - Isolated compilation of unmodified pinned reference components (esp_pid, esp_pr, esp_anti_windup)
#   - Independent double-precision reference models (Ref B incremental, Ref C independent Tustin TF, unified PIDR+AW)
#   - Upstream reference test suites
#   - Regression reference suites (PID, PR, Anti-Windup)
#   - Numerical precision suite (fast default + optional prolonged sweep)

find_library(MATH_LIB m)
set(PIDR_MATH_LINK "")
if(MATH_LIB)
    set(PIDR_MATH_LINK "${MATH_LIB}")
endif()

set(REF_ESP_PID_DIR "${PIDR_REFERENCES_DIR}/esp_pid")
set(REF_ESP_PR_DIR "${PIDR_REFERENCES_DIR}/esp_pr")
set(REF_ESP_AW_DIR "${PIDR_REFERENCES_DIR}/esp_anti_windup")

foreach(_ref_dir IN ITEMS "${REF_ESP_PID_DIR}" "${REF_ESP_PR_DIR}" "${REF_ESP_AW_DIR}")
    if(NOT EXISTS "${_ref_dir}")
        message(FATAL_ERROR
            "Pinned reference repository missing: ${_ref_dir}\n"
            "Run ./scripts/fetch_references.sh to populate ${PIDR_REFERENCES_DIR}."
        )
    endif()
endforeach()

# --- Reference component libraries (compiled untouched with host-only stubs) ---

add_library(ref_esp_pid STATIC "${REF_ESP_PID_DIR}/esp_pid.c")
target_include_directories(ref_esp_pid PUBLIC
    "${REF_ESP_PID_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/references/stubs"
)
target_link_libraries(ref_esp_pid PUBLIC pidr_build_flags ${PIDR_MATH_LINK})

add_library(ref_esp_pr STATIC "${REF_ESP_PR_DIR}/esp_pr.c")
target_include_directories(ref_esp_pr PUBLIC
    "${REF_ESP_PR_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/references/stubs"
)
target_link_libraries(ref_esp_pr PUBLIC pidr_build_flags ${PIDR_MATH_LINK})

add_library(ref_esp_anti_windup STATIC "${REF_ESP_AW_DIR}/esp_anti_windup.c")
target_include_directories(ref_esp_anti_windup PUBLIC
    "${REF_ESP_AW_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/references/stubs"
)
target_link_libraries(ref_esp_anti_windup PUBLIC
    ref_esp_pid
    ref_esp_pr
    pidr_build_flags
    ${PIDR_MATH_LINK}
)

# --- Double-precision reference models (Ref B, Ref C, and unified PIDR+AW) ---

add_library(pidr_ref_models STATIC
    "${CMAKE_CURRENT_SOURCE_DIR}/references/ref_models.c"
)
target_include_directories(pidr_ref_models PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/references"
)
target_link_libraries(pidr_ref_models PUBLIC pidr_build_flags ${PIDR_MATH_LINK})

# --- Upstream original component tests (unmodified; keep assert() active even in Release) ---

add_executable(ref_upstream_esp_pid "${REF_ESP_PID_DIR}/tests/test_esp_pid.c")
target_compile_options(ref_upstream_esp_pid PRIVATE -UNDEBUG)
target_link_libraries(ref_upstream_esp_pid PRIVATE ref_esp_pid)
add_test(NAME ref_upstream_esp_pid COMMAND ref_upstream_esp_pid)

add_executable(ref_upstream_esp_pr "${REF_ESP_PR_DIR}/tests/test_esp_pr.c")
target_compile_options(ref_upstream_esp_pr PRIVATE -UNDEBUG)
target_link_libraries(ref_upstream_esp_pr PRIVATE ref_esp_pr)
add_test(NAME ref_upstream_esp_pr COMMAND ref_upstream_esp_pr)

add_executable(ref_upstream_esp_anti_windup "${REF_ESP_AW_DIR}/tests/test_group.c")
target_compile_options(ref_upstream_esp_anti_windup PRIVATE -UNDEBUG)
target_link_libraries(ref_upstream_esp_anti_windup PRIVATE ref_esp_anti_windup)
add_test(NAME ref_upstream_esp_anti_windup COMMAND ref_upstream_esp_anti_windup)

# --- Phase 1 Regression Reference Suites ---

add_executable(test_ref_pid "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_ref_pid.c")
target_link_libraries(test_ref_pid PRIVATE ref_esp_pid pidr_ref_models)
add_test(NAME test_ref_pid COMMAND test_ref_pid)

add_executable(test_ref_pr "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_ref_pr.c")
target_link_libraries(test_ref_pr PRIVATE ref_esp_pr pidr_ref_models)
add_test(NAME test_ref_pr COMMAND test_ref_pr)

add_executable(test_ref_anti_windup "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_ref_anti_windup.c")
target_link_libraries(test_ref_anti_windup PRIVATE ref_esp_anti_windup pidr_ref_models)
add_test(NAME test_ref_anti_windup COMMAND test_ref_anti_windup)

# --- Phase 1 Numerical Precision Suite (fast + optional prolonged) ---

add_executable(test_numerical_precision "${CMAKE_CURRENT_SOURCE_DIR}/numerical/test_numerical_precision.c")
target_link_libraries(test_numerical_precision PRIVATE ref_esp_pr pidr_ref_models)
if(PIDR_BUILD_LONG_TESTS)
    target_compile_definitions(test_numerical_precision PRIVATE PIDR_LONG_TESTS=1)
endif()
add_test(NAME test_numerical_precision COMMAND test_numerical_precision)

# --- Phase 2 Unit Tests (Memory Contracts, Lifecycle, C++ Compatibility) ---

add_executable(test_phase2_memory_lifecycle "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase2_memory_lifecycle.c")
target_link_libraries(test_phase2_memory_lifecycle PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_pid
    ref_esp_pr
    pidr_build_flags
)
add_test(NAME test_phase2_memory_lifecycle COMMAND test_phase2_memory_lifecycle)

add_executable(test_cpp_compat "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_cpp_compat.cpp")
target_link_libraries(test_cpp_compat PRIVATE embedded_pidr::embedded_pidr pidr_build_flags)
add_test(NAME test_cpp_compat COMMAND test_cpp_compat)

# --- Phase 3 Unit & Regression Tests (Portable PID Core vs esp_pid) ---

add_executable(test_phase3_pid_core "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase3_pid_core.c")
target_link_libraries(test_phase3_pid_core PRIVATE embedded_pidr::embedded_pidr pidr_build_flags)
add_test(NAME test_phase3_pid_core COMMAND test_phase3_pid_core)

add_executable(test_phase3_pid_regression "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase3_pid_regression.c")
target_link_libraries(test_phase3_pid_regression PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_pid
    pidr_build_flags
)
add_test(NAME test_phase3_pid_regression COMMAND test_phase3_pid_regression)

# --- Phase 4 Unit, Scalability & Strict PR Regression Tests ---

add_executable(test_phase4_resonator_core "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase4_resonator_core.c")
target_link_libraries(test_phase4_resonator_core PRIVATE
    embedded_pidr::embedded_pidr
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase4_resonator_core COMMAND test_phase4_resonator_core)

add_executable(test_phase4_pr_regression "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase4_pr_regression.c")
target_link_libraries(test_phase4_pr_regression PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_pr
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase4_pr_regression COMMAND test_phase4_pr_regression)

# --- Phase 5 Unit, Superposition & Composed PIDR Regression Tests ---

add_executable(test_phase5_pidr_unification "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase5_pidr_unification.c")
target_link_libraries(test_phase5_pidr_unification PRIVATE
    embedded_pidr::embedded_pidr
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase5_pidr_unification COMMAND test_phase5_pidr_unification)

add_executable(test_phase5_pidr_regression "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase5_pidr_regression.c")
target_link_libraries(test_phase5_pidr_regression PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_build_flags
)
add_test(NAME test_phase5_pidr_regression COMMAND test_phase5_pidr_regression)

# --- Reproducible Host Benchmark (built on demand, not registered in fast CTest) ---

add_executable(bench_pidr_host "${CMAKE_SOURCE_DIR}/benchmarks/generic/bench_pidr_host.c")
target_link_libraries(bench_pidr_host PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_build_flags
)

# --- Phase 6A Closed-Loop Anti-Windup Policy Prototype Simulation ---

add_executable(sim_phase6a_aw_policies "${CMAKE_CURRENT_SOURCE_DIR}/numerical/sim_phase6a_aw_policies.c")
target_link_libraries(sim_phase6a_aw_policies PRIVATE
    ref_esp_anti_windup
    pidr_ref_models
    pidr_build_flags
)

# --- Phase 6B Centralized Internal Anti-Windup Unit & Regression Tests ---

add_executable(test_phase6b_anti_windup "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase6b_anti_windup.c")
target_link_libraries(test_phase6b_anti_windup PRIVATE
    embedded_pidr::embedded_pidr
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase6b_anti_windup COMMAND test_phase6b_anti_windup)

add_executable(test_phase6b_aw_regression "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase6b_aw_regression.c")
target_link_libraries(test_phase6b_aw_regression PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase6b_aw_regression COMMAND test_phase6b_aw_regression)

# --- Phase 6C External Tracking Unit, Regression & Closed-Loop Tests ---

add_executable(test_phase6c_external_tracking "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase6c_external_tracking.c")
target_link_libraries(test_phase6c_external_tracking PRIVATE
    embedded_pidr::embedded_pidr
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase6c_external_tracking COMMAND test_phase6c_external_tracking)

add_executable(test_phase6c_tracking_regression "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase6c_tracking_regression.c")
target_link_libraries(test_phase6c_tracking_regression PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_pr
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase6c_tracking_regression COMMAND test_phase6c_tracking_regression)

# --- Phase 6D Integrated Validation (Faults, Scalability, Open-Loop Precision, Closed-Loop) ---

add_executable(test_phase6d_integrated_faults_scalability "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phase6d_integrated_faults_scalability.c")
target_link_libraries(test_phase6d_integrated_faults_scalability PRIVATE
    embedded_pidr::embedded_pidr
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase6d_integrated_faults_scalability COMMAND test_phase6d_integrated_faults_scalability)

add_executable(test_phase6d_openloop_precision "${CMAKE_CURRENT_SOURCE_DIR}/regression/test_phase6d_openloop_precision.c")
target_link_libraries(test_phase6d_openloop_precision PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_ref_models
    pidr_build_flags
)
add_test(NAME test_phase6d_openloop_precision COMMAND test_phase6d_openloop_precision)

add_executable(test_phase6d_closed_loop "${CMAKE_CURRENT_SOURCE_DIR}/numerical/test_phase6d_closed_loop.c")
target_link_libraries(test_phase6d_closed_loop PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase6d_closed_loop COMMAND test_phase6d_closed_loop)

# --- Phase 7 Portability, Subnormal/FTZ, Jury Boundary & 200k-Sample Tests ---

add_executable(test_phase7_portability_numerical "${CMAKE_CURRENT_SOURCE_DIR}/numerical/test_phase7_portability_numerical.c")
target_link_libraries(test_phase7_portability_numerical PRIVATE
    embedded_pidr::embedded_pidr
    pidr_ref_models
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase7_portability_numerical COMMAND test_phase7_portability_numerical)

# --- Phase 10A Shared Benchmark & Embedded Validation Infrastructure (Host Runner) ---

add_executable(bench_generic_runner
    "${CMAKE_SOURCE_DIR}/benchmarks/generic/bench_generic_runner.c"
    "${CMAKE_SOURCE_DIR}/benchmarks/common/pidr_bench_stats.c"
    "${CMAKE_SOURCE_DIR}/benchmarks/common/pidr_bench_cases.c"
    "${CMAKE_SOURCE_DIR}/benchmarks/common/pidr_bench_validation.c"
    "${CMAKE_SOURCE_DIR}/benchmarks/common/pidr_bench_orig_compare.c"
)
target_include_directories(bench_generic_runner PRIVATE
    "${CMAKE_SOURCE_DIR}/benchmarks/common"
)
target_compile_definitions(bench_generic_runner PRIVATE
    PIDR_BENCH_HAS_ORIGINALS=1
    PIDR_BENCH_COMPILER_STR="${CMAKE_C_COMPILER_ID}_${CMAKE_C_COMPILER_VERSION}"
    PIDR_BENCH_OPT_STR="${CMAKE_BUILD_TYPE}"
    PIDR_BENCH_LTO_STR="off"
)
target_link_libraries(bench_generic_runner PRIVATE
    embedded_pidr::embedded_pidr
    ref_esp_anti_windup
    pidr_build_flags
    ${PIDR_MATH_LINK}
)
add_test(NAME test_phase10a_bench_validation COMMAND bench_generic_runner --validate-only)
