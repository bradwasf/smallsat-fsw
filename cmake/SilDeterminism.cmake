function(run_and_hash tag seed_args out_var)
  set(json ${OUT_DIR}/determinism_${tag}.json)
  execute_process(
    COMMAND ${SIL_RUN} ${SCENARIO} --quiet --out ${json} ${seed_args}
    RESULT_VARIABLE status
    OUTPUT_VARIABLE output)
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "sil_run failed (${status}):\n${output}")
  endif()
  file(READ ${json} content)
  string(JSON telemetry GET "${content}" telemetry_hash)
  string(JSON truth GET "${content}" truth_hash)
  set(${out_var} "${telemetry}/${truth}" PARENT_SCOPE)
endfunction()

run_and_hash(a "" hash_a)
run_and_hash(b "" hash_b)
run_and_hash(c "--seed;987654321" hash_c)

message(STATUS "run 1: ${hash_a}")
message(STATUS "run 2: ${hash_b}")
message(STATUS "other seed: ${hash_c}")
if(NOT hash_a STREQUAL hash_b)
  message(FATAL_ERROR "same seed produced different telemetry: ${hash_a} vs ${hash_b}")
endif()
if(hash_a STREQUAL hash_c)
  message(FATAL_ERROR "a different seed produced the same telemetry; the hash is not sensitive")
endif()
