add_library(sil_alloc_guard STATIC alloc_guard.cpp)
target_include_directories(sil_alloc_guard PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(sil_alloc_guard PRIVATE sim_warnings)

add_library(sil_harness STATIC harness.cpp scenario.cpp sim_devices.cpp)
target_include_directories(sil_harness PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(sil_harness PUBLIC fsw_app fsw_platform_posix sim_plant sil_alloc_guard PRIVATE sim_warnings)
