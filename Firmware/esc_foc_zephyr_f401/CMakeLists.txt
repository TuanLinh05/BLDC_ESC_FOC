cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esc_foc_zephyr_f401 LANGUAGES C)

target_compile_options(app PRIVATE -fno-math-errno)

target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/core
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/app
)

target_sources(app PRIVATE
    # Layer 1: Pure C99 hardware-independent FOC & safety core (host TDD + 3-phase PMSM SIL verified)
    core/esc_sensors_math.c
    core/esc_foc_math.c
    core/esc_foc_observer.c
    core/esc_foc_smo.c
    core/esc_foc_scope.c
    core/esc_nvm.c
    core/esc_chime.c
    core/esc_foc_ctrl.c
    core/esc_safety.c
    core/esc_protocol.c

    # Layer 2: STM32F401 Zephyr + LL hardware drivers (TIM1 SVPWM, ADC1+DMA2, I2C1 MT6701, Sector-5 Flash, USB CDC)
    drivers/hw_foc_power.c
    drivers/hw_esc_sensors.c
    drivers/hw_mt6701.c
    drivers/hw_flash_nvm.c
    drivers/usb_link.c

    # Layer 3: Zephyr RTOS 3-thread + 16 kHz DMA FOC ISR application
    app/esc_app.c
    src/main.c
)

# Pin 16 kHz DMA ISR hot-path FOC math, observers, controller, and LL drivers to -O2 for zero ISR latency
# regression while keeping Zephyr kernel, USB CDC, HAL, and protocol/app layers compact (-Os).
set_source_files_properties(
    core/esc_sensors_math.c
    core/esc_foc_math.c
    core/esc_foc_observer.c
    core/esc_foc_smo.c
    core/esc_foc_ctrl.c
    drivers/hw_foc_power.c
    drivers/hw_esc_sensors.c
    drivers/hw_mt6701.c
    PROPERTIES COMPILE_OPTIONS "-O2"
)
