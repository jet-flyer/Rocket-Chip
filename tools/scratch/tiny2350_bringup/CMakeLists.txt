cmake_minimum_required(VERSION 3.25)

set(PICO_BOARD "pimoroni_tiny2350" CACHE STRING "Board")

set(RC_REPO_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../..)
include(${RC_REPO_ROOT}/pico_sdk_import.cmake)

project(tiny2350_logger_v2 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)

pico_sdk_init()

# Banner identity only; flight images use cmake/rc_version.cmake.
find_package(Git QUIET)
set(BRINGUP_GIT_HASH "unknown")
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --short=8 HEAD
        WORKING_DIRECTORY ${RC_REPO_ROOT}
        OUTPUT_VARIABLE BRINGUP_GIT_HASH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
endif()

# Same global definitions as the root build where they affect these sources:
# RP2350-E2 workaround (standards/RP2350_ERRATA.md) and the 10 ms CDC stdout
# timeout so a stalled host cannot block the sensor loop.
add_compile_definitions(
    PICO_SW_SPIN_LOCKS_NO_EXTEXCLALL=1
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=10000
)
add_compile_options(-Wall -Wextra -Werror -Wno-unused-parameter)

# Flight drivers and rc_log reused as-is from src/ (no copies).
set(BRINGUP_REPO_SOURCES
    ${RC_REPO_ROOT}/src/drivers/i2c_master.cpp
    ${RC_REPO_ROOT}/src/drivers/icm20948.cpp
    ${RC_REPO_ROOT}/src/drivers/baro_dps310.cpp
    ${RC_REPO_ROOT}/src/log/rc_log.cpp
)

# v2 image name so a bench run of the v1 tiny2350_bringup.uf2 is never
# overwritten; build in its own directory (cmake -B build_v2).
add_executable(tiny2350_logger_v2
    tiny2350_bringup.cpp
    ${BRINGUP_REPO_SOURCES}
)

# Root build's per-file pedantic set for our own sources (not SDK).
set_source_files_properties(tiny2350_bringup.cpp ${BRINGUP_REPO_SOURCES}
    PROPERTIES COMPILE_OPTIONS "-Wpedantic;-Wshadow;-Wfloat-equal;-Wnon-virtual-dtor")

target_include_directories(tiny2350_logger_v2 PRIVATE
    ${RC_REPO_ROOT}/include
    ${RC_REPO_ROOT}/include/rocketchip
    ${RC_REPO_ROOT}/src
    ${RC_REPO_ROOT}/src/drivers
)
target_include_directories(tiny2350_logger_v2 SYSTEM PRIVATE
    ${RC_REPO_ROOT}/EXTERNAL/etl-20.47.1
)
target_compile_definitions(tiny2350_logger_v2 PRIVATE
    TINY_2350_BRINGUP_OK=1
    BRINGUP_GIT_HASH="${BRINGUP_GIT_HASH}"
)

target_link_libraries(tiny2350_logger_v2
    pico_stdlib
    pico_flash
    hardware_flash
    hardware_i2c
    hardware_spi
    hardware_gpio
    hardware_irq
    hardware_watchdog
)

# Same pattern as the root build: SDK and TinyUSB headers as SYSTEM so
# -Wpedantic on our sources does not flag vendor code.
foreach(lib pico_stdlib pico_flash hardware_flash hardware_i2c hardware_spi
        hardware_gpio hardware_irq hardware_watchdog tinyusb_common_base tinyusb_common
        tinyusb_device_unmarked tinyusb_device tinyusb_device_base)
    if(TARGET ${lib})
        set_target_properties(${lib} PROPERTIES SYSTEM TRUE)
    endif()
endforeach()

pico_enable_stdio_usb(tiny2350_logger_v2 1)
pico_enable_stdio_uart(tiny2350_logger_v2 0)
pico_add_extra_outputs(tiny2350_logger_v2)
