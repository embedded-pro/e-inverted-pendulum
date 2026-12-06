add_subdirectory(interfaces)

add_library(inverted_pendulum_bot.ble_link ${EMIL_EXCLUDE_FROM_ALL})

target_include_directories(inverted_pendulum_bot.ble_link PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/../../>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)

target_link_libraries(inverted_pendulum_bot.ble_link PUBLIC
    inverted_pendulum_bot.ble_link.interfaces
    inverted_pendulum_bot.platform_abstraction
    inverted_pendulum_bot.safety_supervisor.interfaces
    inverted_pendulum_bot.balance_control.interfaces
    inverted_pendulum_bot.telemetry.interfaces
    inverted_pendulum_bot.calibration.interfaces
    inverted_pendulum_bot.inertial_sensing.interfaces
    inverted_pendulum_bot.attitude_estimation.interfaces
    services.ble
    services.ble_profile
    infra.timer
)

target_compile_definitions(inverted_pendulum_bot.ble_link PUBLIC
    INVERTED_PENDULUM_BOT_FIRMWARE_VERSION="${PROJECT_VERSION}"
)

target_sources(inverted_pendulum_bot.ble_link PRIVATE
    BleEndpoint.hpp
    BleEndpoint.cpp
    BleLink.hpp
    BleLink.cpp
    CalibrationAccess.hpp
    CalibrationAccess.cpp
    DeviceIdentity.hpp
    DeviceIdentity.cpp
    Notification.hpp
    Notification.cpp
    RobotControlService.hpp
    RobotControlService.cpp
    WireFormat.hpp
    WireFormat.cpp
)

add_subdirectory(test)
