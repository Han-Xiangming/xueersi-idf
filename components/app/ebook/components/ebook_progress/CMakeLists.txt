idf_component_register(
    SRCS "ebook_progress.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash freertos player
)
