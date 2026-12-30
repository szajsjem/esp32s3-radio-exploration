set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

idf_component_register(SRCS "app_main.c" "pack8.S" "dec.c" "dec.S" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES esp_sdr sdr_os bigfft board_xtal esp_timer esp_driver_dma esp_mm esp_driver_gpio esp_hal_clock spi_flash esp_hw_support)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-O2")

# The build stamp (apps/build_stamp.cmake), as in cell_scan.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-O2;-include;${stamp_h}"
                                                  OBJECT_DEPENDS ${stamp_h})
