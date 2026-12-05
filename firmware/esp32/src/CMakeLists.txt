idf_component_register(
    SRCS main.cpp
        ../components/communication/i2c_target_node.cpp
        ../components/motor/actuator_task.cpp
        ../components/motor/encoder.cpp
        ../components/motor/h_bridge.cpp
        ../components/motor/motor.cpp
        ../components/motor/pid.cpp
    INCLUDE_DIRS ../include "${CMAKE_CURRENT_BINARY_DIR}"
    REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_pcnt esp_timer
)

set(ROS_CONFIG_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../src/trekking_config/config")
if(NOT EXISTS "${ROS_CONFIG_DIR}/vehicle.json")
    set(ROS_CONFIG_DIR "${CMAKE_CURRENT_LIST_DIR}/../config")
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${ROS_CONFIG_DIR}/vehicle.json" "${ROS_CONFIG_DIR}/bridge.json")
file(READ "${ROS_CONFIG_DIR}/vehicle.json" vehicle_json)
file(READ "${ROS_CONFIG_DIR}/bridge.json" bridge_json)
foreach(parameter IN ITEMS max_steer_rad max_wheel_rad_s encoder_ticks_per_rev)
    string(JSON ${parameter} GET "${vehicle_json}" "${parameter}" value)
endforeach()
string(JSON watchdog_s GET "${bridge_json}" esp32_watchdog_timeout_s)
string(JSON command_rate_hz GET "${bridge_json}" command_rate_hz)
configure_file("${CMAKE_CURRENT_LIST_DIR}/../include/vehicle_profile.hpp.in"
               "${CMAKE_CURRENT_BINARY_DIR}/vehicle_profile.hpp" @ONLY)
