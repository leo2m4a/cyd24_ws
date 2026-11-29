idf_component_register(SRCS "cam_udp_tx.c"
                    INCLUDE_DIRS "."
					REQUIRES esp32-camera esp_wifi esp_netif esp_event nvs_flash lwip esp_timer)
