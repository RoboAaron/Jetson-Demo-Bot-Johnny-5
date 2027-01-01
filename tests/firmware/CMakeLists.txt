cmake_minimum_required(VERSION 3.10)
project(firmware_tests C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Enable warnings
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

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

add_executable(ino_simulation_tests
    sim_ino/test_ino_simulation.cpp
)
target_include_directories(ino_simulation_tests PRIVATE
    sim_ino/mocks
    ../../teensy_balance_cascaded
)

add_executable(phone_link_tests
    test_phone_link.cpp
)

add_executable(gamepad_link_tests
    test_gamepad_link.cpp
)

# Link math library
target_link_libraries(firmware_tests m)
target_link_libraries(safety_containment_tests m)
target_link_libraries(tilt_upright_repro_test m)
target_link_libraries(ino_simulation_tests m)

# Enable testing
enable_testing()
add_test(NAME firmware_tests COMMAND firmware_tests)
add_test(NAME safety_containment_tests COMMAND safety_containment_tests)
add_test(NAME tilt_upright_repro_test COMMAND tilt_upright_repro_test)
add_test(NAME ino_simulation_tests COMMAND ino_simulation_tests)
add_test(NAME phone_link_tests COMMAND phone_link_tests)
add_test(NAME gamepad_link_tests COMMAND gamepad_link_tests)
