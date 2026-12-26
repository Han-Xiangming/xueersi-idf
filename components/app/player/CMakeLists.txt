idf_component_register(
    SRCS "player.c"
    INCLUDE_DIRS "."
    REQUIRES audio
             sd
             esp-libhelix-mp3
)
