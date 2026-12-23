cmake_minimum_required(VERSION 3.10)
project(BRT_test LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include_directories(include)

add_executable(can_test
    src/can_interface.cpp
    src/brt_sensor.cpp
    src/sensor_array.cpp
    src/force_estimator.cpp
    src/main.cpp
)

add_executable(single_sensor_test
    src/can_interface.cpp
    src/brt_sensor.cpp
    src/single_sensor_test.cpp
)

find_package(json-c CONFIG REQUIRED)
foreach(app multi_sensor_test zero_sensors all_sensor_test)
    add_executable(${app}
        src/can_interface.cpp
        src/brt_sensor.cpp
        src/sensor_array.cpp
        src/calibration.cpp
        src/${app}.cpp
    )
    target_link_libraries(${app} PRIVATE json-c::json-c)
endforeach()
target_sources(all_sensor_test PRIVATE src/imu_angles.cpp)
