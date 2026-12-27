cmake_minimum_required(VERSION 3.10)
project(firmware_tests C)

set(CMAKE_C_STANDARD 11)

# Enable warnings
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

# Add test executables
add_executable(firmware_tests
    test_balance_logic.c
)

add_executable(safety_containment_tests
    test_safety_containment.c
)

add_executable(tilt_upright_repro_test
    test_tilt_upright_repro.c
)

# Link math library
target_link_libraries(firmware_tests m)
target_link_libraries(safety_containment_tests m)
target_link_libraries(tilt_upright_repro_test m)

# Enable testing
enable_testing()
add_test(NAME firmware_tests COMMAND firmware_tests)
add_test(NAME safety_containment_tests COMMAND safety_containment_tests)
add_test(NAME tilt_upright_repro_test COMMAND tilt_upright_repro_test)
