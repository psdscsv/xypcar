idf_component_register(SRCS "led_manager.c"
                            "attitude_control.c"
                            "ble_control.c"
                            "car_control.c"
                            "encoder.c"
                            "main.c"
                            "motor_control.c"
                            "mpu6050.c"
                            "wifi_manager.c"
                            "web_control.c"
                            "espnow_remote.c"
                       PRIV_REQUIRES spi_flash
                       INCLUDE_DIRS ""
                       REQUIRES
                        bt
                        esp_wifi
                        espnow_common
                        nvs_flash
                        esp_netif
                        lwip
                        esp_event
                        esp_http_server
                        driver
                        led_strip
                        esp_adc
                        esp_timer
                        )