file(GLOB_RECURSE SRCS "src/*.cpp")

# MQTT client + cJSON for the cloud server connection. They're built into
# ESP-IDF 5.x; in ESP-IDF 6.x they come from the component registry instead
# (declared in idf_component.yml), so only name them here for 5.x.
set(HYDRO_EXTRA_REQUIRES "")
if(IDF_VERSION_MAJOR LESS 6)
    list(APPEND HYDRO_EXTRA_REQUIRES mqtt json wifi_provisioning)
endif()

idf_component_register(SRCS "main.cpp" "src/wifi.c" "src/sensor_data.c" "src/hydro_config.c" "src/hydro_mqtt.c" "src/hydro_prov.c" "src/dosing_pump.cpp" "src/grow_light.cpp" "src/mixer_motor.cpp" "src/pH_sensor.cpp" "src/tds_sensor.cpp" "src/water_level.cpp" "src/water_temperature.cpp" "src/water_pump.cpp" ${SRCS}
                       PRIV_REQUIRES spi_flash esp_driver_gpio esp_driver_spi esp_driver_uart esp_wifi nvs_flash esp_timer QuickPID wpa_supplicant esp_netif lwip ${HYDRO_EXTRA_REQUIRES}
                       REQUIRES OneWire Adafruit_ADS1X15 Adafruit_BusIO DFRobot_PH DallasTemperature
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES ca.pem client.crt client.key)

# pH calibration reads typed commands from the console port; the driver depends on which one it is.
if(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
    idf_component_get_property(_me ${COMPONENT_NAME} COMPONENT_LIB)
    target_link_libraries(${_me} PRIVATE idf::esp_driver_usb_serial_jtag)
endif()
