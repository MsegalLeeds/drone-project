cmake_minimum_required(VERSION 3.20)

project(drone_flight_controller C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(drone_sim
        src/main.c
        src/control/pid.c
        src/control/flight_controller.c
        src/estimation/attitude.c
        src/simulation/simulated_imu.c
        src/mixer/mixer.c
        include/imu.h
        src/imu.c
)

target_include_directories(drone_sim PRIVATE include)

target_link_libraries(drone_sim m)

enable_testing()

add_executable(test_pid
        tests/test_pid.c
        src/control/pid.c
)

target_include_directories(test_pid PRIVATE include)
target_link_libraries(test_pid m)

add_test(NAME pid_tests COMMAND test_pid)


add_executable(test_simulation
        tests/test_simulation.c
        src/simulation/simulated_imu.c
        src/imu.c
        src/mixer/mixer.c
)

target_include_directories(test_simulation PRIVATE include)
target_link_libraries(test_simulation m)

add_test(NAME simulation_tests COMMAND test_simulation)

add_executable(test_attitude
        tests/test_attitude.c
        src/estimation/attitude.c
)

target_include_directories(test_attitude PRIVATE include)
target_link_libraries(test_attitude m)

add_test(NAME attitude_tests COMMAND test_attitude)

add_executable(test_imu
        tests/test_imu.c
        src/imu.c
)

target_include_directories(test_imu PRIVATE include)
target_link_libraries(test_imu m)

add_test(NAME imu_tests COMMAND test_imu)

add_executable(test_closed_loop
        tests/test_closed_loop.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/simulation/simulated_imu.c
        src/mixer/mixer.c
)

target_include_directories(test_closed_loop PRIVATE include)
target_link_libraries(test_closed_loop m)

add_test(NAME closed_loop_tests COMMAND test_closed_loop)

add_executable(test_mixer
        tests/test_mixer.c
        src/mixer/mixer.c
)

target_include_directories(test_mixer PRIVATE include)
target_link_libraries(test_mixer m)

add_test(NAME mixer_tests COMMAND test_mixer)

add_executable(test_flight_controller
        tests/test_flight_controller.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/mixer/mixer.c
)

target_include_directories(
        test_flight_controller
        PRIVATE
        include
)

target_link_libraries(
        test_flight_controller
        m
)

add_test(
        NAME flight_controller_tests
        COMMAND test_flight_controller
)

add_executable(test_attitude_control_2d
        tests/test_attitude_control_2d.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/simulation/simulated_imu.c
        src/mixer/mixer.c
)

target_include_directories(
        test_attitude_control_2d
        PRIVATE
        include
)

target_link_libraries(
        test_attitude_control_2d
        m
)

add_test(
        NAME attitude_control_2d_tests
        COMMAND test_attitude_control_2d
)

add_executable(test_attitude_control_3d
        tests/test_attitude_control_3d.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/simulation/simulated_imu.c
        src/mixer/mixer.c
)

target_include_directories(
        test_attitude_control_3d
        PRIVATE
        include
)

target_link_libraries(
        test_attitude_control_3d
        m
)

add_test(
        NAME attitude_control_3d_tests
        COMMAND test_attitude_control_3d
)

# Higher-fidelity model: motor lag, inertia, tilted thrust, sensor noise.
add_executable(test_quad_model
        tests/test_quad_model.c
        src/simulation/quad_model.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/mixer/mixer.c
)

target_include_directories(test_quad_model PRIVATE include)
target_link_libraries(test_quad_model m)

add_test(NAME quad_model_tests COMMAND test_quad_model)

add_executable(test_sensor_model
        tests/test_sensor_model.c
        src/simulation/sensor_model.c
        src/simulation/quad_model.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/mixer/mixer.c
)

target_include_directories(test_sensor_model PRIVATE include)
target_link_libraries(test_sensor_model m)

add_test(NAME sensor_model_tests COMMAND test_sensor_model)

add_executable(test_altitude_controller
        tests/test_altitude_controller.c
        src/control/altitude_controller.c
        src/simulation/sensor_model.c
        src/simulation/quad_model.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/mixer/mixer.c
)

target_include_directories(test_altitude_controller PRIVATE include)
target_link_libraries(test_altitude_controller m)

add_test(NAME altitude_controller_tests COMMAND test_altitude_controller)

# Fault detection (ML). Weights come from software/ml/train_fault_model.py.
set(FAULT_SIM_SOURCES
        src/ml/fault_features.c
        src/ml/fault_scenario.c
        src/control/altitude_controller.c
        src/simulation/sensor_model.c
        src/simulation/quad_model.c
        src/control/flight_controller.c
        src/control/pid.c
        src/estimation/attitude.c
        src/imu.c
        src/mixer/mixer.c
)

add_executable(generate_fault_dataset
        tools/generate_fault_dataset.c
        ${FAULT_SIM_SOURCES}
)

target_include_directories(generate_fault_dataset PRIVATE include)
target_link_libraries(generate_fault_dataset m)

add_executable(test_fault_detector
        tests/test_fault_detector.c
        src/ml/fault_detector.c
        ${FAULT_SIM_SOURCES}
)

target_include_directories(test_fault_detector PRIVATE include)
target_link_libraries(test_fault_detector m)

add_test(NAME fault_detector_tests COMMAND test_fault_detector)
# LSM6DSO driver, tested against a fake sensor on a fake SPI bus.
add_executable(test_lsm6dso
        tests/test_lsm6dso.c
        src/drivers/lsm6dso.c
)

target_include_directories(test_lsm6dso PRIVATE include)
target_link_libraries(test_lsm6dso m)

add_test(NAME lsm6dso_tests COMMAND test_lsm6dso)

if(APPLE)
    add_subdirectory(../stm32 "${CMAKE_CURRENT_BINARY_DIR}/stm32")
endif()
