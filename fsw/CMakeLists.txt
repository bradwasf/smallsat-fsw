function(fsw_library name)
  add_library(${name} STATIC ${ARGN})
  target_include_directories(${name} PUBLIC ${CMAKE_SOURCE_DIR})
  target_link_libraries(${name} PUBLIC fsw_dict PRIVATE fsw_flight_rules)
  set_property(GLOBAL APPEND PROPERTY FSW_FLIGHT_LIBRARIES ${name})
endfunction()

fsw_library(fsw_core core/event_log.cpp)
fsw_library(fsw_sched sched/cyclic_executive.cpp)
target_link_libraries(fsw_sched PUBLIC fsw_core)
fsw_library(fsw_params params/param_table.cpp)
target_link_libraries(fsw_params PUBLIC fsw_core)
fsw_library(fsw_comms
  comms/space_packet.cpp comms/cobs.cpp comms/command_validator.cpp
  comms/telemetry_scheduler.cpp comms/command_sequencer.cpp)
target_link_libraries(fsw_comms PUBLIC fsw_core)
fsw_library(fsw_fdir fdir/fdir.cpp fdir/watchdog.cpp)
target_link_libraries(fsw_fdir PUBLIC fsw_core fsw_sched)
fsw_library(fsw_mode mode/mode_manager.cpp)
target_link_libraries(fsw_mode PUBLIC fsw_core)

fsw_library(fsw_platform_posix platform/posix/steady_clock.cpp platform/posix/udp_link.cpp)
target_link_libraries(fsw_platform_posix PUBLIC fsw_core fsw_comms)

fsw_library(fsw_gnc gnc/geomag.cpp gnc/ephemeris.cpp gnc/mekf.cpp gnc/control.cpp gnc/gyro_manager.cpp)
target_link_libraries(fsw_gnc PUBLIC fsw_core)

fsw_library(fsw_app app/flight_software.cpp)
target_link_libraries(fsw_app PUBLIC fsw_core fsw_sched fsw_params fsw_comms fsw_fdir fsw_mode fsw_gnc)
