cmake_minimum_required(VERSION 3.10)
project(amr_ackermann_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_executable(vehicle_controller src/vehicle_controller.cpp)
ament_target_dependencies(vehicle_controller rclcpp std_msgs)

install(TARGETS vehicle_controller DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/keyboard_teleop.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME keyboard_teleop)

install(PROGRAMS scripts/ultrasonic_sensor.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME ultrasonic_sensor)

install(PROGRAMS scripts/imu_sensor.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME imu_sensor)

install(PROGRAMS scripts/obstacle_detector.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME obstacle_detector)

install(PROGRAMS scripts/wheel_encoders.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME wheel_encoders)

install(PROGRAMS scripts/ekf_localization.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME ekf_localization)

install(PROGRAMS scripts/environment_map.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME environment_map)
install(PROGRAMS scripts/node_monitor.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME node_monitor)
install(PROGRAMS scripts/task_panel.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME task_panel)

install(PROGRAMS scripts/autonomous_driver.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME autonomous_driver)

install(PROGRAMS scripts/lane_detector.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME lane_detector)

install(DIRECTORY launch model config worlds rviz
        DESTINATION share/${PROJECT_NAME})

ament_package()
