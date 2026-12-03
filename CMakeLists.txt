cmake_minimum_required(VERSION 3.16)
project(hil_flight_testbed C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Sayisal tip kurali: cekirdekte double yok.
# Cekirdek float-only. Ayni bayraklar host (SIL) tarafinda da gecerli ki
# SIL ile HIL sayisal olarak sapmasin.
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wdouble-promotion)
endif()
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-fsingle-precision-constant)
endif()

add_subdirectory(autopilot)
