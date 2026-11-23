set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")

# get_filename_component()

# add_custom_command(
#         OUTPUT ${CMAKE_CURRENT_SOURCE_DIR}/src/hr_command.cpp
#         COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_SOURCE_DIR}/src/hr_command.cpp.in ${CMAKE_CURRENT_SOURCE_DIR}/src/hr_command.cpp
#         ARGS --grpc_out ${OUT_DIR}
#         COMMENT "Copy hr_command.cpp.in to hr_command.cpp"
#         VERBATIM
# )

set(SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src")
set(INC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/inc")

set(SOURCES 
        ${SRC_DIR}/main.cpp
        ${SRC_DIR}/hr_logger.cpp
        ${SRC_DIR}/hr_command.cpp
        ${SRC_DIR}/hr_error.cpp
        ${SRC_DIR}/hr_pos_check.cpp
        #config
        ${SRC_DIR}/config/hr_config.cpp
        ${SRC_DIR}/config/hr_main_config.cpp
        ${SRC_DIR}/config/hr_serial_config.cpp
        ${SRC_DIR}/config/hr_servo_config.cpp
        ${SRC_DIR}/config/hr_battery_group_config.cpp
        ${SRC_DIR}/config/hr_control_board_config.cpp
        ${SRC_DIR}/config/hr_air_conditioning_config.cpp
        ${SRC_DIR}/config/hr_logger_config.cpp
        ${SRC_DIR}/config/hr_cache_config.cpp
        ${SRC_DIR}/config/hr_command_config.cpp
        ${SRC_DIR}/config/hr_servo_config_config.cpp
        ${SRC_DIR}/config/hr_wind_speed_direction_config.cpp
        ${SRC_DIR}/config/hr_temperature_humidity_config.cpp
        ${SRC_DIR}/config/hr_sm45bl_config.cpp
        ${SRC_DIR}/config/hr_robot_proxy_config.cpp
        #robot (ZMQ client to local elibot_control)
        ${SRC_DIR}/robot/hr_robot_state_cache.cpp
        ${SRC_DIR}/robot/hr_robot_zmq_client.cpp
        #device
        ${SRC_DIR}/device/hr_modbus_rtu.cpp
        ${SRC_DIR}/device/hr_modbus_rtu_servo.cpp
        ${SRC_DIR}/device/hr_device.cpp
        ${SRC_DIR}/device/hr_battery.cpp
        ${SRC_DIR}/device/hr_control_board.cpp
        ${SRC_DIR}/device/hr_modbus_rtu_air_conditioning.cpp
        ${SRC_DIR}/device/hr_device_util.cpp
        ${SRC_DIR}/device/hr_servo_util.cpp
        ${SRC_DIR}/device/hr_control_board_util.cpp
        ${SRC_DIR}/device/hr_wind_speed_direction.cpp
        ${SRC_DIR}/device/hr_temperature_humidity.cpp
        ${SRC_DIR}/device/hr_modbus_sm45bl_mb.cpp
        ${SRC_DIR}/device/hr_sm45bl_util.cpp
        ${SRC_DIR}/device/air_conditioning_util.cpp
        #thread
        ${SRC_DIR}/thread/hr_thread.cpp
        ${SRC_DIR}/thread/hr_command_thread.cpp
        ${SRC_DIR}/thread/hr_stop_signal_thread.cpp
        ${SRC_DIR}/thread/hr_servo_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_battery_cabin_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_air_conditioning_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_control_board_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_sensor_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_sm45bl_monitor_thread.cpp
        ${SRC_DIR}/thread/hr_robot_monitor_thread.cpp
        #store
        ${SRC_DIR}/store/hr_store.cpp
        ${SRC_DIR}/store/hr_cache.cpp
        ${SRC_DIR}/store/hr_calibration.cpp
        #action
        ${SRC_DIR}/action/hr_action.cpp
        ${SRC_DIR}/action/hr_action_command.cpp
        ${SRC_DIR}/action/hr_action_set_pos.cpp
        ${SRC_DIR}/action/hr_action_wait_pos.cpp
        ${SRC_DIR}/action/hr_action_wait_origin.cpp
        ${SRC_DIR}/action/hr_action_robot.cpp
        #service
        ${SRC_DIR}/service/service_types.cpp
        ${SRC_DIR}/service/Service.cpp
        ${SRC_DIR}/service/Report.pb.cc

)
set(INCLUDE_DIRS 
        ${INC_DIR}
        ${INC_DIR}/config
        ${INC_DIR}/device
        ${INC_DIR}/thread
        ${INC_DIR}/store
        ${INC_DIR}/action
        ${INC_DIR}/robot

        ${SRC_DIR}/service

        "${LIBMODBUS_INCLUDE_DIR}"
        "${LIBSQLITE_INCLUDE_DIR}"
        "${LIBLUA_INCLUDE_DIR}"
        "${THRIFT_INCLUDE_DIR}"

        # "${CMAKE_CURRENT_SOURCE_DIR}/../libs/protobuf/src"

)

add_executable(main_app ${SOURCES})

target_include_directories(main_app PRIVATE ${INCLUDE_DIRS})

target_link_libraries(main_app PRIVATE 
    libzmq
    cppzmq
    yaml-cpp
    spdlog
    modbus
    thrift
    #    sqlite3
    #    lua
    #    libxml++
    LibXml2
    redis++
    libprotobuf
    elibot_message::codec
    absl::strings
    Boost::date_time
)

target_link_directories(main_app PRIVATE 
        "${LIBMODBUS_LIB_DIR}"
        "${LIBSQLITE_LIB_DIR}"
        "${LIBLUA_LIB_DIR}"  
)