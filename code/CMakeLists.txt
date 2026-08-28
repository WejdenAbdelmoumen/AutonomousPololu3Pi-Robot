cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED ENV{PICO_SDK_PATH})
    message(FATAL_ERROR "Environment variable PICO_SDK_PATH is not defined. Please set it and try again.")
endif()

if(NOT DEFINED ENV{POLOLU_LIB_PATH})
    message(FATAL_ERROR "Environment variable POLOLU_LIB_PATH is not defined. Please set it and try again.")
endif()

include("$ENV{PICO_SDK_PATH}/pico_sdk_init.cmake")

project(project C CXX ASM)
add_compile_options(-Wall -Wextra)

pico_sdk_init()

add_subdirectory("$ENV{POLOLU_LIB_PATH}" pololu_3pi_2040_robot)

add_executable(main 
    main.c
    calibration.c
    line_follower.c
    balance.c
    autonomous_drive.c

)

# Generate PIO header for quadrature encoder (after target is defined)
pico_generate_pio_header(main ${CMAKE_CURRENT_LIST_DIR}/quadrature_encoder.pio)
pico_enable_stdio_usb(main 1)
pico_enable_stdio_uart(main 0)
pico_add_extra_outputs(main)
target_link_libraries(main 
    pololu_3pi_2040_robot
    hardware_gpio
    hardware_pio
    hardware_i2c
)
