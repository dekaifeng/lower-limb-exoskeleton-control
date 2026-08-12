cmake_minimum_required(VERSION 3.16)
project(exo_control_embedded VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(EXO_WARNING_FLAGS -Wall -Wextra -Wpedantic -Wconversion -Wshadow)

add_library(exo_control SHARED
    src/exo_controller.c
    src/exo_dynamics.c
)
target_include_directories(exo_control
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_options(exo_control PRIVATE ${EXO_WARNING_FLAGS})
target_link_libraries(exo_control PUBLIC m)
set_target_properties(exo_control PROPERTIES
    OUTPUT_NAME exo_control
    POSITION_INDEPENDENT_CODE ON
)

add_library(exo_control_static STATIC
    src/exo_controller.c
    src/exo_dynamics.c
)
target_include_directories(exo_control_static
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_options(exo_control_static PRIVATE ${EXO_WARNING_FLAGS})
target_link_libraries(exo_control_static PUBLIC m)
set_target_properties(exo_control_static PROPERTIES OUTPUT_NAME exo_control)

add_executable(replay_controller tools/replay_controller.c)
target_include_directories(replay_controller PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/config)
target_compile_options(replay_controller PRIVATE ${EXO_WARNING_FLAGS})
target_link_libraries(replay_controller PRIVATE exo_control_static)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_controller tests/test_controller.c)
    target_include_directories(test_controller PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/config)
    target_compile_options(test_controller PRIVATE ${EXO_WARNING_FLAGS})
    target_link_libraries(test_controller PRIVATE exo_control_static)
    add_test(NAME embedded_controller COMMAND test_controller)

    add_executable(test_dynamics tests/test_dynamics.c)
    target_include_directories(test_dynamics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/config)
    target_compile_options(test_dynamics PRIVATE ${EXO_WARNING_FLAGS})
    target_link_libraries(test_dynamics PRIVATE exo_control_static)
    add_test(NAME embedded_dynamics COMMAND test_dynamics)

    add_test(
        NAME embedded_replay_rejects_bad_csv
        COMMAND replay_controller
            --controller pd
            --input ${CMAKE_CURRENT_SOURCE_DIR}/testdata/invalid_input.csv
            --output ${CMAKE_CURRENT_BINARY_DIR}/invalid_output.csv
    )
    set_tests_properties(embedded_replay_rejects_bad_csv PROPERTIES WILL_FAIL TRUE)

    add_test(
        NAME embedded_replay_rejects_missing_columns
        COMMAND replay_controller
            --controller pd
            --input ${CMAKE_CURRENT_SOURCE_DIR}/testdata/missing_columns.csv
            --output ${CMAKE_CURRENT_BINARY_DIR}/missing_columns_output.csv
    )
    set_tests_properties(embedded_replay_rejects_missing_columns PROPERTIES WILL_FAIL TRUE)

    add_test(
        NAME embedded_replay_rejects_nonfinite_values
        COMMAND replay_controller
            --controller inverse_dynamics
            --input ${CMAKE_CURRENT_SOURCE_DIR}/testdata/nonfinite_input.csv
            --output ${CMAKE_CURRENT_BINARY_DIR}/nonfinite_output.csv
    )
    set_tests_properties(embedded_replay_rejects_nonfinite_values PROPERTIES WILL_FAIL TRUE)
endif()
