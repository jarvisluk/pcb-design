cmake_minimum_required(VERSION 3.16)
project(pcb_optimizer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_executable(pcb_opt src/main.cpp)
target_include_directories(pcb_opt PRIVATE src)

enable_testing()
add_executable(test_pcb_opt tests/test_pcb_opt.cpp)
target_include_directories(test_pcb_opt PRIVATE src)
add_test(NAME test_pcb_opt COMMAND test_pcb_opt)
