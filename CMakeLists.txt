cmake_minimum_required(VERSION 3.5)
project(AKFSFSimulation)

set(CMAKE_CXX_STANDARD 11)

find_package (Eigen3 3.3 REQUIRED NO_MODULE)

# Simulator (from the AKFSF course, modified for EKF/UKF switching)
set(SIM_CPP
    src/main.cpp
    src/display.cpp
    src/beacons.cpp
    src/sensors.cpp
    src/simulation.cpp
    src/utils.cpp
)

# Capstone filters (EKF & UKF)
set(FILTER_CPP
    src/filters/vehicle_models.cpp
    src/filters/kalman_filter.cpp
    src/filters/ekf.cpp
    src/filters/ukf.cpp
)

add_executable(${PROJECT_NAME}
        ${SIM_CPP}
        ${FILTER_CPP}
        )

# filters/ include the simulator headers (car.h, sensors.h, ...) directly
target_include_directories(${PROJECT_NAME} PRIVATE src)

target_link_libraries(${PROJECT_NAME}
        SDL2
        SDL2_ttf
        Eigen3::Eigen
        )

# Copy the font next to the executable
add_custom_command(TARGET ${PROJECT_NAME} PRE_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_SOURCE_DIR}/data/ $<TARGET_FILE_DIR:${PROJECT_NAME}>)
