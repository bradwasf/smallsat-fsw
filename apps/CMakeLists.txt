add_executable(sil_run sil_run.cpp)
target_link_libraries(sil_run PRIVATE sil_harness sim_warnings)

add_executable(fsw_rt fsw_rt.cpp)
target_link_libraries(fsw_rt PRIVATE sil_harness sim_warnings)

add_executable(fsw_footprint fsw_footprint.cpp)
target_link_libraries(fsw_footprint PRIVATE fsw_app sim_warnings)
