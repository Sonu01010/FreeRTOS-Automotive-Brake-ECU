cmake_minimum_required(VERSION 3.16)
project(BrakeECU_FreeRTOS C)
set(CMAKE_C_STANDARD 11)

add_library(freertos_config INTERFACE)
target_include_directories(freertos_config SYSTEM INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_definitions(freertos_config INTERFACE projCOVERAGE_TEST=0)

set(FREERTOS_HEAP "4" CACHE STRING "" FORCE)
set(FREERTOS_PORT "GCC_POSIX" CACHE STRING "" FORCE)
add_subdirectory(FreeRTOS-Kernel)

add_executable(brake_ecu src/main.c)
target_include_directories(brake_ecu PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(brake_ecu PRIVATE freertos_kernel freertos_config pthread)
