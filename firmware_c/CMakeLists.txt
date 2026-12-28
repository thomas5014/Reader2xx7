cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Point at the pico-sdk already vendored inside the MicroPython checkout,
# rather than the ~/pico/pico-sdk checkout or any environment variable --
# the C drivers this project reuses (nt35510_c/, cst3240_c/) were built and
# tested against this exact copy (including the CYW43_PIO_CLOCK_DIV_INT and
# PSRAM-related SDK investigation earlier this project), so pin to it
# explicitly instead of leaving it to whatever PICO_SDK_PATH happens to be
# set in the shell.
set(PICO_SDK_PATH "/Users/thomas/micropython/lib/pico-sdk")

# Board header: a copy of ports/rp2/boards/RPR480/rpr480.h (see
# rpr480_board.h for why it's a copy, not a shared file). PICO_BOARD must
# match the header's filename (minus .h) exactly -- the SDK looks for
# "<PICO_BOARD>.h" in PICO_BOARD_HEADER_DIRS.
list(APPEND PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR})
set(PICO_BOARD "rpr480_board")
set(PICO_PLATFORM "rp2350")
set(PICO_NUM_GPIOS 48)

include(pico_sdk_import.cmake)

project(rpr480_bare C CXX ASM)

pico_sdk_init()

# --- LVGL ---------------------------------------------------------------
# Compiled directly from source (file(GLOB_RECURSE ...)) rather than via
# LVGL's own CMakeLists.txt/env_support machinery: that machinery branches
# on ESP_PLATFORM/ZEPHYR_BASE/MICROPY_DIR/else-desktop, and the desktop
# branch pulls in things (Kconfig options, SDL-oriented defaults) meant for
# a hosted OS build, not bare-metal. Globbing the sources directly is the
# common pattern for bare pico-sdk + LVGL projects and keeps this simple.
#
# This uses the LVGL checkout already present in this workspace
# (Reader2xx7/lvgl/, one directory up) rather than the copy vendored inside
# lv_binding_micropython for the MicroPython build -- both are 9.3.0, so
# either works, but this one doesn't require reaching outside this project.
set(LVGL_DIR "${CMAKE_CURRENT_LIST_DIR}/../lvgl")
file(GLOB_RECURSE LVGL_SOURCES ${LVGL_DIR}/src/*.c)

# LV_CONF_PATH (an absolute path, as a compile definition) tells LVGL's own
# lv_conf_internal.h exactly which lv_conf.h to #include, instead of
# searching the include path for one named "lv_conf.h" -- must be visible
# to every translation unit that includes any lvgl header, LVGL's own
# sources and ours alike, since it controls struct layouts (LV_COLOR_DEPTH
# etc.) that both sides need to agree on.
add_compile_definitions(LV_CONF_PATH="${CMAKE_CURRENT_LIST_DIR}/lv_conf.h")

# Same idea as LV_CONF_PATH above, for oofatfs: ff.h's own #include FFCONF_H
# (not a literal "ffconf.h", a macro -- that's how the real MicroPython rp2
# build points it at its ffconf.h too, see ports/rp2/CMakeLists.txt) needs
# this defined for every translation unit that includes ff.h, or it bails
# out at its own "Wrong configuration file" #error before defining any of
# its real types/macros -- which is why that error cascades into a wall of
# seemingly unrelated "FF_MAX_SS undeclared" etc. errors elsewhere.
add_compile_definitions(FFCONF_H="${CMAKE_CURRENT_LIST_DIR}/src/fatfs/ffconf.h")

add_library(lvgl STATIC ${LVGL_SOURCES})
target_include_directories(lvgl PUBLIC
    # So `#include "lvgl/lvgl.h"` (used the same way modlvport.c used it)
    # resolves: this needs to be the *parent* of the lvgl/ directory, i.e.
    # Reader2xx7/ itself, since lvgl.h sits at LVGL_DIR's own root here
    # (${LVGL_DIR}/lvgl.h) rather than nested another level down the way
    # lv_binding_micropython's copy was.
    "${LVGL_DIR}/.."
)

# --- Drivers --------------------------------------------------------------
# cst3240_c and sdio_rp2350 are reused as-is from the MicroPython build
# (ports/rp2/cst3240_c, ports/rp2/sdio_rp2350) -- referenced in place rather
# than copied, so there's one copy of each and no risk of the two builds
# drifting apart. sdio_rp2350.cpp is the only C++ translation unit in this
# build (everything else is C) -- it's a plain pico-sdk PIO driver with
# extern "C" linkage, no MicroPython dependency, so it links in cleanly
# alongside src/SDIO.c (which ports modsdio.c's SD-card protocol layer, see
# that file's header comment).
#
# nt35510_c is the exception: it's now a local copy (src/nt35510_c/), not
# referenced in place, because the DMA draw path is diverging on purpose
# (becoming non-blocking for double-buffered LVGL render/flush) -- see that
# file's own header comment.
set(MPY_RP2_DIR "/Users/thomas/micropython/ports/rp2")

add_executable(rpr480_bare
    src/main.c
    src/BUSADC.c
    src/RV3028.c
    src/INA226.c
    src/WS2818.c
    src/LIS2DW12.c
    src/SDIO.c
    src/DRV2605L.c
    src/PSRAM.c
    src/jpeg_decode.c
    src/jpeg_strip_dma.c
    src/jpeg_stream.c
    src/jpeg_stream_fatfs.c
    src/jpeg_stream_bench.c
    src/jpeg_doc.c
    src/jpeg_viewer.c
    src/psram_feed.c
    src/psram_feed_bench.c
    src/jpeg_prof_decoder.c
    src/jpeg_var_decoder.c
    src/jpeg_count_decoder.c
    src/jpeg_profile.c
    src/usb_drive.c
    src/usb_descriptors.c
    src/fatfs/ff.c
    src/fatfs/ffunicode.c
    src/fatfs/diskio.c
    src/nt35510_c/nt35510.c
    ${MPY_RP2_DIR}/cst3240_c/cst3240.c
    ${MPY_RP2_DIR}/sdio_rp2350/src/sdio_rp2350.cpp
)
target_include_directories(rpr480_bare PRIVATE
    src
    src/fatfs
    ${MPY_RP2_DIR}
    ${MPY_RP2_DIR}/sdio_rp2350/include
)

target_link_libraries(rpr480_bare
    pico_stdlib
    hardware_gpio
    hardware_i2c
    hardware_pio
    hardware_dma
    hardware_xip_cache
    hardware_clocks
    hardware_sync
    hardware_pwm
    hardware_adc
    hardware_watchdog
    hardware_vreg
    pico_multicore
    tinyusb_device
    lvgl
)

# newlib-nano strips float support from printf/sprintf by default; pull it
# back in. Covers both plain printf("%f") and lv_label_set_text_fmt("%.2f"),
# since LV_USE_STDLIB_SPRINTF is set to LV_STDLIB_CLIB -- they're the same
# underlying C library formatter, not two separate code paths.
target_link_options(rpr480_bare PRIVATE
    -Wl,-u,_printf_float
)

# USB CDC for stdio (printf), no UART -- matches how the board has actually
# been accessed all project (USB REPL in the MicroPython build).
pico_enable_stdio_usb(rpr480_bare 1)
pico_enable_stdio_uart(rpr480_bare 0)

# The SD card as a USB drive next to the serial port (src/usb_drive.c): the
# app links tinyusb_device itself and supplies tusb_config.h and the composite
# descriptors (src/usb_descriptors.c). Linking TinyUSB directly turns off
# pico_stdio_usb's defaults for that case; these keep its behaviour as before:
# it still calls tusb_init(), runs tud_task() from its background IRQ, and
# keeps the 1200-baud and picotool resets into BOOTSEL.
target_compile_definitions(rpr480_bare PRIVATE
    PICO_STDIO_USB_ENABLE_TINYUSB_INIT=1
    PICO_STDIO_USB_ENABLE_IRQ_BACKGROUND_TASK=1
    PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=1
    PICO_STDIO_USB_ENABLE_RESET_VIA_VENDOR_INTERFACE=1
    PICO_STDIO_USB_USE_DEFAULT_DESCRIPTORS=0
)

# PSRAM warm-reset soak test (src/main.c PSRAM_REBOOT_TEST): boots per
# power-on, off unless configured, e.g. cmake -DPSRAM_REBOOT_TEST=20 ..
if(DEFINED PSRAM_REBOOT_TEST)
    target_compile_definitions(rpr480_bare PRIVATE PSRAM_REBOOT_TEST=${PSRAM_REBOOT_TEST})
endif()

# PSRAM bring-up must not touch flash while the QMI is in direct mode (see
# src/PSRAM.c). Check the linked ELF on every build; a failure fails the build
# before the UF2 is written.
find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_custom_command(TARGET rpr480_bare POST_BUILD
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/check_psram_direct.py
            $<TARGET_FILE:rpr480_bare> --objdump ${CMAKE_OBJDUMP}
    COMMENT "Checking PSRAM bring-up for flash dependencies during QMI direct mode"
    VERBATIM)

pico_add_extra_outputs(rpr480_bare)
