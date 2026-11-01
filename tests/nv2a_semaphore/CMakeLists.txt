cmake_minimum_required(VERSION 3.20)
project(nv2a_semaphore_test C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(nv2a_semaphore_test
    test_nv2a_semaphore.c
    ../../src/kernel/nv2a_semaphore.c
)
target_include_directories(nv2a_semaphore_test PRIVATE ../../src/kernel)

enable_testing()
add_test(NAME nv2a_semaphore COMMAND nv2a_semaphore_test)
