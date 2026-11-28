set(FSW_DICTIONARY ${CMAKE_SOURCE_DIR}/dictionary/smallsat.yaml)
set(FSW_DICTGEN ${CMAKE_SOURCE_DIR}/tools/dictgen/generate.py)
set(FSW_GENERATED_DIR ${CMAKE_BINARY_DIR}/generated)
set(FSW_DICT_HEADER_DIR ${FSW_GENERATED_DIR}/fsw/dict)
set(FSW_DICT_HEADERS
  ${FSW_DICT_HEADER_DIR}/enums.hpp
  ${FSW_DICT_HEADER_DIR}/telemetry.hpp
  ${FSW_DICT_HEADER_DIR}/commands.hpp
  ${FSW_DICT_HEADER_DIR}/events.hpp
  ${FSW_DICT_HEADER_DIR}/params.hpp
  ${FSW_DICT_HEADER_DIR}/reflect.hpp)

find_program(UV_EXECUTABLE uv)
if(UV_EXECUTABLE)
  set(FSW_PYTHON ${UV_EXECUTABLE} run --quiet --project ${CMAKE_SOURCE_DIR}/ground python)
else()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(FSW_PYTHON ${Python3_EXECUTABLE})
endif()

set(FSW_DICT_STAMP ${FSW_GENERATED_DIR}/dictionary.stamp)
add_custom_command(
  OUTPUT ${FSW_DICT_STAMP}
  BYPRODUCTS ${FSW_DICT_HEADERS}
  COMMAND ${FSW_PYTHON} ${FSW_DICTGEN} ${FSW_DICTIONARY}
          --cpp-out ${FSW_DICT_HEADER_DIR}
          --py-out ${CMAKE_SOURCE_DIR}/ground/smallsat_ground/dictionary_gen.py
          --icd-out ${CMAKE_SOURCE_DIR}/docs/ICD.md
  COMMAND ${CMAKE_COMMAND} -E touch ${FSW_DICT_STAMP}
  DEPENDS ${FSW_DICTIONARY} ${FSW_DICTGEN}
  COMMENT "Generating dictionary code from smallsat.yaml"
  VERBATIM)
add_custom_target(dictionary_generate DEPENDS ${FSW_DICT_STAMP})

add_library(fsw_dict INTERFACE)
add_dependencies(fsw_dict dictionary_generate)
target_include_directories(fsw_dict INTERFACE ${FSW_GENERATED_DIR} ${CMAKE_SOURCE_DIR})
