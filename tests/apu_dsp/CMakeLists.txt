cmake_minimum_required(VERSION 3.20)
project(apu_dsp_integration_test C)

set(CMAKE_C_STANDARD 11)
add_subdirectory(../.. runtime)

add_executable(apu_dsp_integration_test test_dsp_integration.c)
target_include_directories(apu_dsp_integration_test PRIVATE
    ../../src
    ../../src/apu
)
target_link_libraries(apu_dsp_integration_test PRIVATE xbox_apu)

enable_testing()
add_test(NAME apu_dsp_integration COMMAND apu_dsp_integration_test)
set_tests_properties(apu_dsp_integration PROPERTIES
    ENVIRONMENT "RECOMP_AUDIO=0"
)
