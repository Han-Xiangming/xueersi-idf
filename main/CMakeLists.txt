idf_component_register(
    SRCS "main.c"
    PRIV_REQUIRES audio
                  battery
                  board
                  bluetooth_audio
                  buttons
                  ebook
                  ebook_progress
                  esp_driver_uart
                  esp_hal_uart
                  esp_system
                  fonts
                  lcd
                  lvgl
                  nvs_flash
                  player
                  sd
                  ui
)
