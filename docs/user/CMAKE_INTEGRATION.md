# Generic CMake Integration Guide

`embedded_pidr` provides a standalone CMake build (`CMakeLists.txt`, minimum CMake 3.16) that works with zero framework dependencies and without the optional `.references/` directory.

---

## 1. Available CMake Options

Only the following options are implemented in [`CMakeLists.txt`](../../CMakeLists.txt):

| Option | Default | Description |
|---|---|---|
| `PIDR_BUILD_TESTS` | `ON` | Build host CTest suites (disable when embedding via `add_subdirectory()`). |
| `PIDR_BUILD_LONG_TESTS` | `OFF` | Enable prolonged numerical precision tests (hundreds of thousands to millions of samples). |
| `PIDR_ENABLE_SANITIZERS` | `OFF` | Enable AddressSanitizer and UndefinedBehaviorSanitizer (`-fsanitize=address,undefined`) on GCC/Clang. |
| `BUILD_SHARED_LIBS` | `OFF` (CMake standard) | Build `embedded_pidr` as a shared library (`.so`/`.dylib`/`.dll`) instead of static (`.a`). |
| `PIDR_REFERENCES_DIR` | `${CMAKE_CURRENT_SOURCE_DIR}/.references` | Optional path to pinned reference repositories for regression tests only; **not** required to build the library or consumer applications. |

---

## 2. Consuming via `add_subdirectory()` (C99 and C++)

See the verified consumer project in [`examples/generic/CMakeLists.txt`](../../examples/generic/CMakeLists.txt):

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_control_app LANGUAGES C CXX)

set(PIDR_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/embedded_pidr)

# C99 consumer
add_executable(app_c main.c)
target_link_libraries(app_c PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(app_c PRIVATE c_std_99)

# C++17 consumer
add_executable(app_cpp main.cpp)
target_link_libraries(app_cpp PRIVATE embedded_pidr::embedded_pidr)
target_compile_features(app_cpp PRIVATE cxx_std_17)
```

---

## 3. Building Static and Shared Libraries

```sh
# Static library (default), tests disabled
cmake -S . -B build-static -DCMAKE_BUILD_TYPE=Release -DPIDR_BUILD_TESTS=OFF
cmake --build build-static

# Shared library, tests disabled
cmake -S . -B build-shared -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DPIDR_BUILD_TESTS=OFF
cmake --build build-shared

# Full host test suite with sanitizers
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DPIDR_BUILD_TESTS=ON -DPIDR_ENABLE_SANITIZERS=ON
cmake --build build-asan
ctest --test-dir build-asan --output-on-failure
```

> **Compiler Flag Rule**: Never compile `embedded_pidr` with `-ffast-math` or `-Ofast`, as they break `isfinite()`/`NaN`/`Inf` safety checks and IEEE-754 guarantees.
