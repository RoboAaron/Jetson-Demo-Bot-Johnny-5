cmake_minimum_required(VERSION 3.10)
project(firmware_tests C)

set(CMAKE_C_STANDARD 11)

# Enable warnings
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

# Add test executables
add_executable(firmware_tests
    test_balance_logic.c
)

add_executable(safety_tests
    test_safety_failsafes.c
)

# Link math library
target_link_libraries(firmware_tests m)
target_link_libraries(safety_tests m)

# Enable testing
enable_testing()
add_test(NAME firmware_tests COMMAND firmware_tests)
add_test(NAME safety_tests COMMAND safety_tests)
