# bigfft: cache-aware FFT / FFT correlation over PSRAM (bigfft.h). The sub-FFT is esp-dsp's S3 int16 kernel
# (third_party/esp-dsp), the twiddle step the PIE rotate kernel of components/lte_phy (assembled here too: an app
# links bigfft or lte_phy, not both).
set(tp ${CMAKE_CURRENT_LIST_DIR}/../../third_party)
set(dsp ${tp}/esp-dsp/modules)
set(dsp_srcs "${dsp}/fft/fixed/dsps_fft2r_sc16_aes3.S")

idf_component_register(SRCS "bigfft.c" "bigfft_kernel.c" "bigfft_pie.S" ${dsp_srcs}
                            "${CMAKE_CURRENT_LIST_DIR}/../lte_phy/pie_rotate.S"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES heap esp_hw_support)
set_source_files_properties(bigfft.c bigfft_kernel.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(${dsp_srcs} PROPERTIES
  COMPILE_DEFINITIONS "CONFIG_DSP_OPTIMIZED=1"
  INCLUDE_DIRECTORIES "${dsp}/fft/include;${dsp}/common/include")
