cmake_minimum_required(VERSION 3.16)
project(ads131m04_driver C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(ads131m04 STATIC src/ads131m04.c)
target_include_directories(ads131m04 PUBLIC include)
target_compile_options(ads131m04 PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror)

enable_testing()
add_executable(test_ads131m04 test/test_ads131m04.c)
target_link_libraries(test_ads131m04 PRIVATE ads131m04)
target_compile_options(test_ads131m04 PRIVATE -Wall -Wextra)
add_test(NAME ads131m04_unit_tests COMMAND test_ads131m04)
