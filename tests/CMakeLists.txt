function(fsw_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE GTest::gtest_main)
  target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR})
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
endfunction()

fsw_test(test_core
  unit/test_containers.cpp unit/test_crc.cpp unit/test_math.cpp unit/test_byte_io.cpp unit/test_event_log.cpp
  unit/test_bus.cpp)
target_link_libraries(test_core PRIVATE fsw_core)
gtest_discover_tests(test_core TEST_PREFIX unit. PROPERTIES LABELS unit)

fsw_test(test_threads unit/test_spsc_threads.cpp)
target_link_libraries(test_threads PRIVATE fsw_comms)
# A single label: older CMake releases (seen with 3.28 and 3.31) keep only the first entry of a
# list-valued property passed to gtest_discover_tests, which left the tsan test preset (filtered on
# this label) with nothing to run.
gtest_discover_tests(test_threads TEST_PREFIX unit. PROPERTIES LABELS threads)

fsw_test(test_framework
  unit/test_sched.cpp unit/test_params.cpp unit/test_comms.cpp unit/test_fdir.cpp unit/test_mode.cpp)
target_link_libraries(test_framework PRIVATE fsw_params fsw_comms fsw_fdir fsw_mode)
gtest_discover_tests(test_framework TEST_PREFIX unit. PROPERTIES LABELS unit)

fsw_test(test_gnc unit/test_gnc_models.cpp unit/test_gnc_estimation.cpp unit/test_gnc_control.cpp)
target_link_libraries(test_gnc PRIVATE fsw_gnc)
gtest_discover_tests(test_gnc TEST_PREFIX unit. PROPERTIES LABELS unit)

fsw_test(test_dictionary unit/test_dictionary.cpp)
target_link_libraries(test_dictionary PRIVATE fsw_core)
gtest_discover_tests(test_dictionary TEST_PREFIX unit. PROPERTIES LABELS unit)

if(FSW_ALLOC_GUARD_HOOKS)
  fsw_test(test_alloc_guard unit/test_alloc_guard.cpp)
  target_link_libraries(test_alloc_guard PRIVATE sil_alloc_guard)
  gtest_discover_tests(test_alloc_guard TEST_PREFIX unit. PROPERTIES LABELS unit)
endif()

add_executable(xlang_tool tools/xlang_tool.cpp)
target_link_libraries(xlang_tool PRIVATE fsw_comms sim_warnings)

if(UV_EXECUTABLE)
  add_test(NAME python.ground_tests
    COMMAND ${UV_EXECUTABLE} run --quiet --project ${CMAKE_SOURCE_DIR}/ground
            pytest -q ${CMAKE_SOURCE_DIR}/ground/tests)
  set_tests_properties(python.ground_tests PROPERTIES
    LABELS python
    ENVIRONMENT "XLANG_TOOL=$<TARGET_FILE:xlang_tool>;SIL_RUN=$<TARGET_FILE:sil_run>;SCENARIO_DIR=${CMAKE_SOURCE_DIR}/scenarios")
  add_test(NAME python.dictionary_up_to_date
    COMMAND ${UV_EXECUTABLE} run --quiet --project ${CMAKE_SOURCE_DIR}/ground python ${FSW_DICTGEN} ${FSW_DICTIONARY}
            --py-out ${CMAKE_SOURCE_DIR}/ground/smallsat_ground/dictionary_gen.py
            --icd-out ${CMAKE_SOURCE_DIR}/docs/ICD.md --check)
  set_tests_properties(python.dictionary_up_to_date PROPERTIES LABELS python)
endif()

set(SIL_OUT ${CMAKE_BINARY_DIR}/sil)
file(MAKE_DIRECTORY ${SIL_OUT})

function(sil_scenario name)
  add_test(NAME sil.${name}
    COMMAND sil_run ${CMAKE_SOURCE_DIR}/scenarios/${name}.scn
            --out ${SIL_OUT}/${name}.json --record ${SIL_OUT}/${name}.tlm)
  set_tests_properties(sil.${name} PROPERTIES LABELS sil TIMEOUT 1800)
endfunction()

sil_scenario(01_detumble)
sil_scenario(02_sun_acquisition)
sil_scenario(03_nominal_pointing)
sil_scenario(03b_coarse_pointing)
sil_scenario(04_momentum_management)
sil_scenario(04b_momentum_no_dumping)
sil_scenario(05_gyro_failover)
sil_scenario(06_wheel_seizure)
sil_scenario(07a_gyro_loss_safe)
sil_scenario(07b_attitude_error_safe)
sil_scenario(08_command_rejection)
sil_scenario(09_overrun_watchdog)
sil_scenario(11_stored_sequence)
sil_scenario(12_parameter_persistence)
sil_scenario(13_star_tracker_outage)

add_test(NAME sil.10_determinism_in_process
  COMMAND sil_run ${CMAKE_SOURCE_DIR}/scenarios/05_gyro_failover.scn --repeat 3 --quiet)
add_test(NAME sil.10_determinism_across_processes
  COMMAND ${CMAKE_COMMAND} -DSIL_RUN=$<TARGET_FILE:sil_run>
          -DSCENARIO=${CMAKE_SOURCE_DIR}/scenarios/06_wheel_seizure.scn -DOUT_DIR=${SIL_OUT}
          -P ${CMAKE_SOURCE_DIR}/cmake/SilDeterminism.cmake)
set_tests_properties(sil.10_determinism_in_process sil.10_determinism_across_processes
  PROPERTIES LABELS sil TIMEOUT 1800)
if(FSW_ALLOC_GUARD_HOOKS)
  add_test(NAME sil.zero_heap_after_init
    COMMAND ${CMAKE_COMMAND} -DSIL_RUN=$<TARGET_FILE:sil_run>
            -DSCENARIO=${CMAKE_SOURCE_DIR}/scenarios/03_nominal_pointing.scn -DOUT_DIR=${SIL_OUT}
            -P ${CMAKE_SOURCE_DIR}/cmake/SilZeroHeap.cmake)
  set_tests_properties(sil.zero_heap_after_init PROPERTIES LABELS sil TIMEOUT 1800)
endif()

get_property(flight_libraries GLOBAL PROPERTY FSW_FLIGHT_LIBRARIES)
set(flight_library_files "")
foreach(library IN LISTS flight_libraries)
  list(APPEND flight_library_files $<TARGET_FILE:${library}>)
endforeach()
string(REPLACE ";" "|" flight_library_files "${flight_library_files}")
if(NOT FSW_SANITIZER AND NOT FSW_COVERAGE)
  add_test(NAME rules.no_heap_exceptions_rtti_stdio_symbols
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} "-DLIBRARIES=${flight_library_files}"
            -P ${CMAKE_SOURCE_DIR}/cmake/CheckFlightSymbols.cmake)
  set_tests_properties(rules.no_heap_exceptions_rtti_stdio_symbols PROPERTIES LABELS rules)
endif()

add_test(NAME sil.timing_profile
  COMMAND sil_run ${CMAKE_SOURCE_DIR}/scenarios/03_nominal_pointing.scn --profile --quiet
          --out ${SIL_OUT}/timing_profile.json)
set_tests_properties(sil.timing_profile PROPERTIES LABELS sil RUN_SERIAL TRUE TIMEOUT 1800)
