cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esc_sensorless_zephyr_f401 LANGUAGES C)

target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/app
)

target_sources(app PRIVATE
    # Layer 1: Pure C99 hardware-independent logic (host TDD verified)
    core/esc_sensors_math.c
    core/esc_sensorless.c
    core/esc_safety.c
    core/esc_protocol.c

    # Layer 2: STM32F401 Zephyr + LL hardware drivers (TIM1+TIM2 ISR, ADC1+DMA2, USB CDC)
    drivers/hw_esc_power.c
    drivers/hw_esc_sensors.c
    drivers/usb_link.c

    # Layer 3: Zephyr RTOS 3-thread application
    app/esc_app.c
    src/main.c
)
