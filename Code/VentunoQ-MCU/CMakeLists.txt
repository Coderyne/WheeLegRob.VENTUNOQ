cmake_minimum_required(VERSION 3.22)

# 本文件仅首次生成，后续可手动维护。

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME VentunoQ)

# 导出编译命令供 clangd 索引。
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})

add_subdirectory(cmake/stm32cubemx)

# 自定义库搜索路径
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/BSP/robot_io.c
    User/BSP/ws2812.c
    User/App/app_led.c
    User/BSP/uart_callbacks.c
    User/BSP/fault_diag.c
    User/BSP/vofa_uart.c
    User/App/app_vofa.c
    User/Protocol/vofa_protocol.c

    # 补充 CubeMX 未包含的 USBX 设备控制器驱动。
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_callback.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_endpoint_create.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_endpoint_destroy.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_endpoint_reset.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_endpoint_stall.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_endpoint_status.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_frame_number_get.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_function.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_initialize.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_initialize_complete.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_interrupt_handler.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_transfer_abort.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_transfer_request.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_transfer_run.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/usbx/common/usbx_stm32_device_controllers/ux_dcd_stm32_uninitialize.c

    ${CMAKE_CURRENT_SOURCE_DIR}/User/App/app_status.c
)

# 1.248 us 更新中断，在 Debug 下也优化灯板驱动。
set_source_files_properties(User/BSP/ws2812.c PROPERTIES COMPILE_OPTIONS "-O2")

option(UART5_LOOPBACK "Run PB6 to PB5 loopback instead of IMU polling" OFF)
option(MOTOR_ZERO_ONLY "Disable homing and all nonzero motor output" OFF)
option(IMU_PROBE "Run staged USART3 transport and attitude diagnostics" OFF)
if(IMU_PROBE AND UART5_LOOPBACK)
    message(FATAL_ERROR "Select only one serial test mode")
endif()
if(IMU_PROBE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE IMU_PROBE)
endif()
if(UART5_LOOPBACK)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Tests)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Tests/uart5_loopback.c)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE UART5_LOOPBACK)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/App/app_imu.c User/Devices/DM_IMU/dm_imu.c)
    if(IMU_PROBE)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/BSP/imu_poll.c)
    else()
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/BSP/imu_irq.c User/BSP/motor_bus.c
            User/App/app_chassis.c User/Devices/Unitree/unitree.c
            User/Control/chassis.c User/Control/balance.c)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MOTOR_POLL)
        if(MOTOR_ZERO_ONLY)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MOTOR_ZERO_ONLY)
        else()
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ROS2_CDC)
            target_sources(${CMAKE_PROJECT_NAME} PRIVATE User/App/app_ros2.c User/App/app_buzzer.c
                User/BSP/xbox_uart.c User/Devices/Xbox/xbox_receiver.c User/Control/xbox.c
                User/Protocol/ros2_protocol.c User/Control/control_source.c)
        endif()
    endif()
endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User/Config
    User/BSP
    User/Devices/DM_IMU
    User/Devices/Unitree
    User/Devices/Xbox
    User/Control
    User/Protocol
    ${CMAKE_CURRENT_SOURCE_DIR}/User/App
)

# 自定义编译宏
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
)

# 移除 C++ 工程误引入的 ob 库。
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    VERBATIM)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)
