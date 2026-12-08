idf_component_register(
    SRCS "OneWire.cpp"
    INCLUDE_DIRS "."
    REQUIRES arduino-esp32
)

# ESP-IDF 5.5 builds components with -Werror -Wextra; this old library trips
# -Wtype-limits (unsigned pin >= 0 in OneWire_direct_gpio.h). Harmless, so silence it.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-type-limits)
