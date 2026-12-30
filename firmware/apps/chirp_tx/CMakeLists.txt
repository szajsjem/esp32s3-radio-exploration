# chirp_tx: the transmit side of the chirp_corr over-the-air test. Plays one up/down chirp pair (chirp_corr's
# reference waveform) every period through the S3's own radio (esp_sdr DAC playback), at the weakest power step,
# default 2450 MHz (2.4 GHz ISM). Transmit is off at boot: `tx on` starts it. No PSRAM needed (4 MB boards).
cmake_minimum_required(VERSION 3.22)

set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(chirp_tx)
