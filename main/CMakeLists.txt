idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES button easy_gpio lora log esp_timer esp_driver_ledc esp_driver_gpio)
