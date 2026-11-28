add_library(sim_plant STATIC plant.cpp)
target_include_directories(sim_plant PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(sim_plant PUBLIC fsw_gnc PRIVATE sim_warnings)
