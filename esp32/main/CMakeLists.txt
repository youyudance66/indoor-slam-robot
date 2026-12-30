idf_component_register(SRCS "uart_probe.c" "probe_link.c" "wifi_probe.c" "wifi_state.c" "gateway_probe.c"
                           "ros_probe.c" "epoch_sync.c" "epoch_xrce.c" "agent_probe.c" "agent_probe_xrce.c" "telemetry.c" "telemetry_bridge.c" "wheel_trace.c" "ros_messages.c" "protocol/robot_protocol.c"
                           "control_gate.c" "control_console.c" "control_bridge.c" "control_ros_input.c" "control_runtime.c" "lidar_bridge.c" "rear_lidar_guard.c" "wireless_wire.c" "wireless_endpoint.c"
                       INCLUDE_DIRS "." "protocol"
                       REQUIRES esp_driver_uart esp_driver_gpio esp_driver_usb_serial_jtag esp_psram spi_flash esp_timer
                                esp_wifi esp_event esp_netif nvs_flash lwip
                                esp_hw_support mbedtls micro_ros_espidf_component)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=uxr_sync_session")
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=uxr_create_session")

# Resident Nav2: use the general Twist control gate.
