cmake_minimum_required(VERSION 3.25)
project(smallsat_fsw VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(FSW_SANITIZER "" CACHE STRING "Sanitizer set: empty, 'address' (ASan+UBSan) or 'thread'")
option(FSW_COVERAGE "Instrument for clang source-based coverage" OFF)
option(FSW_FUZZ "Build libFuzzer targets (needs a clang with libFuzzer)" OFF)
option(FSW_BUILD_TESTS "Build unit tests and SIL scenario tests" ON)

# The flight libraries are built with -fno-rtti (see fsw_flight_rules), so their polymorphic
# classes never emit typeinfo. UBSan's vptr check needs that typeinfo whenever RTTI-enabled code
# (SIL harness, tools, tests) uses those classes, so it is the one UBSan check left out.
if(FSW_SANITIZER STREQUAL "address")
  add_compile_options(-fsanitize=address,undefined -fno-sanitize=vptr -fno-sanitize-recover=undefined
                      -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined -fno-sanitize=vptr)
elseif(FSW_SANITIZER STREQUAL "thread")
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
elseif(NOT FSW_SANITIZER STREQUAL "")
  message(FATAL_ERROR "Unknown FSW_SANITIZER '${FSW_SANITIZER}'")
endif()

# The SIL heap guard counts allocations by replacing the global operator new/delete. The ASan and
# TSan runtimes own those operators (TSan fails to link, ASan reports alloc-dealloc mismatches), so
# sanitizer builds use the guard without its hooks and skip the tests that depend on it. The
# zero-heap-after-init check runs in every non-sanitizer build.
if(FSW_SANITIZER)
  set(FSW_ALLOC_GUARD_HOOKS OFF)
else()
  set(FSW_ALLOC_GUARD_HOOKS ON)
endif()

if(FSW_COVERAGE)
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "FSW_COVERAGE needs clang")
  endif()
  add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
  add_link_options(-fprofile-instr-generate)
endif()

add_library(fsw_flight_rules INTERFACE)
target_compile_options(fsw_flight_rules INTERFACE
  -fno-exceptions -fno-rtti
  -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror)

add_library(sim_warnings INTERFACE)
target_compile_options(sim_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Werror)

include(cmake/Dictionary.cmake)

add_subdirectory(fsw)
add_subdirectory(sim)
add_subdirectory(sil)
add_subdirectory(apps)

if(FSW_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SYSTEM)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  include(GoogleTest)
  add_subdirectory(tests)
endif()

add_subdirectory(fuzz)
