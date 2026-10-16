# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.13)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD pico_w CACHE STRING "Target board")

if(NOT DEFINED ENV{PICO_SDK_PATH})
    set(ENV{PICO_SDK_PATH} "$ENV{USERPROFILE}/.pico-sdk/sdk/2.3.1")
endif()

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(ms01_pico_w_buttons C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ms01_pico_w_buttons main.c)
target_link_libraries(ms01_pico_w_buttons pico_stdlib pico_cyw43_arch_none)

pico_enable_stdio_usb(ms01_pico_w_buttons 1)
pico_enable_stdio_uart(ms01_pico_w_buttons 0)
pico_add_extra_outputs(ms01_pico_w_buttons)
