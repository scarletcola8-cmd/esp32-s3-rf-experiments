cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
# NoModem components (https://github.com/jonathanmuller/NoModem, commit 445aef72bcbe0102623b29ad655ddbb141cb01c4).
# Default: clone NoModem into <repo>/third_party/NoModem. Or set the NOMODEM_DIR environment variable.
if(DEFINED ENV{NOMODEM_DIR} AND NOT "$ENV{NOMODEM_DIR}" STREQUAL "")
    set(NOMODEM_DIR "$ENV{NOMODEM_DIR}")
else()
    get_filename_component(NOMODEM_DIR "${CMAKE_CURRENT_LIST_DIR}/../../third_party/NoModem" ABSOLUTE)
endif()
if(NOT EXISTS "${NOMODEM_DIR}/components/esp_sdr")
    message(FATAL_ERROR "NoModem components not found at ${NOMODEM_DIR}/components. Clone NoModem into third_party/NoModem or set NOMODEM_DIR.")
endif()
set(EXTRA_COMPONENT_DIRS "${NOMODEM_DIR}/components")
set(SDKCONFIG_DEFAULTS "${NOMODEM_DIR}/components/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(bistatic_radar)
