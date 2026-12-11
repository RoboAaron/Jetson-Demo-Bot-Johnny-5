cmake_minimum_required(VERSION 3.10)
project(firmware_tests C)

set(CMAKE_C_STANDARD 11)

# Enable warnings
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

# Add test executable
add_executable(firmware_tests
    test_balance_logic.c
)

# Link math library
target_link_libraries(firmware_tests m)

# Enable testing
enable_testing()
add_test(NAME firmware_tests COMMAND firmware_tests)
