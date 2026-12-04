# create board design

source $ad_hdl_dir/projects/common/xilinx/adi_fir_filter_bd.tcl

# default ports

create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddrx_rtl:1.0 ddr
create_bd_intf_port -mode Master -vlnv xilinx.com:display_processing_system7:fixedio_rtl:1.0 fixed_io

create_bd_port -dir O spi0_csn_2_o
create_bd_port -dir O spi0_csn_1_o
create_bd_port -dir O spi0_csn_0_o
create_bd_port -dir I spi0_csn_i
create_bd_port -dir I spi0_clk_i
create_bd_port -dir O spi0_clk_o
create_bd_port -dir I spi0_sdo_i
create_bd_port -dir O spi0_sdo_o
create_bd_port -dir I spi0_sdi_i

# 18 EMIO GPIO in the stock design; 22 here. The extra four (bits 21:18) are
# the header pins that tx_gpio_bitmap hands back to Linux whenever the
# bit-map flag is clear, so they stay usable as ordinary GPIO.
create_bd_port -dir I -from 21 -to 0 gpio_i
create_bd_port -dir O -from 21 -to 0 gpio_o
create_bd_port -dir O -from 21 -to 0 gpio_t

# The four header pins themselves, driven either by EMIO GPIO or by the low
# nibble of the transmit sample. See tx_gpio_bitmap.v.
# SkyPluto: system_top.v leaves sample_gpio_o/_t unconnected - those JP5 pins are
# the I2S input and the control UART here - so this path is trimmed by Vivado.
create_bd_port -dir O -from 3 -to 0 sample_gpio_o
create_bd_port -dir O -from 3 -to 0 sample_gpio_t

create_bd_port -dir O spi_csn_o
create_bd_port -dir I spi_csn_i
create_bd_port -dir I spi_clk_i
create_bd_port -dir O spi_clk_o
create_bd_port -dir I spi_sdo_i
create_bd_port -dir O spi_sdo_o
create_bd_port -dir I spi_sdi_i


# instance: sys_ps7

ad_ip_instance processing_system7 sys_ps7

# ps7 settings

ad_ip_parameter sys_ps7 CONFIG.PCW_PRESET_BANK0_VOLTAGE {LVCMOS 3.3V}
ad_ip_parameter sys_ps7 CONFIG.PCW_PRESET_BANK1_VOLTAGE {LVCMOS 1.8V}
ad_ip_parameter sys_ps7 CONFIG.PCW_PACKAGE_NAME clg400
ad_ip_parameter sys_ps7 CONFIG.PCW_GPIO_MIO_GPIO_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_ENET0_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_ENET0_ENET0_IO "MIO 16 .. 27"
ad_ip_parameter sys_ps7 CONFIG.PCW_ENET0_GRP_MDIO_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_ENET0_GRP_MDIO_IO "MIO 52 .. 53"

ad_ip_parameter sys_ps7 CONFIG.PCW_USE_S_AXI_HP1 1
ad_ip_parameter sys_ps7 CONFIG.PCW_USE_S_AXI_HP2 1
ad_ip_parameter sys_ps7 CONFIG.PCW_EN_CLK1_PORT 1
ad_ip_parameter sys_ps7 CONFIG.PCW_EN_RST1_PORT 1
ad_ip_parameter sys_ps7 CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ 100.0
ad_ip_parameter sys_ps7 CONFIG.PCW_FPGA1_PERIPHERAL_FREQMHZ 200.0

ad_ip_parameter sys_ps7 CONFIG.PCW_GPIO_EMIO_GPIO_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_GPIO_EMIO_GPIO_IO 22
ad_ip_parameter sys_ps7 CONFIG.PCW_SPI1_PERIPHERAL_ENABLE 0
ad_ip_parameter sys_ps7 CONFIG.PCW_I2C0_PERIPHERAL_ENABLE 0
ad_ip_parameter sys_ps7 CONFIG.PCW_SD0_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_SDIO_PERIPHERAL_FREQMHZ 50
ad_ip_parameter sys_ps7 CONFIG.PCW_UART1_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_UART1_UART1_IO {MIO 8 .. 9}
ad_ip_parameter sys_ps7 CONFIG.PCW_I2C1_PERIPHERAL_ENABLE 0
ad_ip_parameter sys_ps7 CONFIG.PCW_QSPI_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_QSPI_GRP_SINGLE_SS_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_SPI0_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_SPI0_SPI0_IO EMIO
ad_ip_parameter sys_ps7 CONFIG.PCW_TTC0_PERIPHERAL_ENABLE 0
ad_ip_parameter sys_ps7 CONFIG.PCW_USE_FABRIC_INTERRUPT 1
ad_ip_parameter sys_ps7 CONFIG.PCW_USB0_PERIPHERAL_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_GPIO_MIO_GPIO_IO MIO
ad_ip_parameter sys_ps7 CONFIG.PCW_USB0_RESET_IO {MIO 46}
ad_ip_parameter sys_ps7 CONFIG.PCW_USB0_RESET_ENABLE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_IRQ_F2P_INTR 1
ad_ip_parameter sys_ps7 CONFIG.PCW_IRQ_F2P_MODE REVERSE
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_0_PULLUP {enabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_9_PULLUP {enabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_10_PULLUP {enabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_11_PULLUP {enabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_48_PULLUP {enabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_49_PULLUP {disabled}
ad_ip_parameter sys_ps7 CONFIG.PCW_MIO_53_PULLUP {enabled}


# DDR MT41K256M16 HA-125 (32M, 32bit, 8banks)

ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_PARTNO {MT41K256M16 RE-125}
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_BUS_WIDTH {32 Bit}
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_USE_INTERNAL_VREF 0
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_TRAIN_WRITE_LEVEL 1
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_TRAIN_READ_GATE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_TRAIN_DATA_EYE 1
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_DQS_TO_CLK_DELAY_0 0.048
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_DQS_TO_CLK_DELAY_1 0.050
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_BOARD_DELAY0 0.241
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_BOARD_DELAY1 0.240

# DDR at 400 MHz instead of 533 MHz (CL 6 / CWL 5 instead of 7 / 6): on a cold board with this design in the FPGA the DDR
# lost CPU writes at 533 MHz (the old contents in 8-byte groups: U-Boot crashes, corrupt kernel or ramdisk) until the board
# had been on for ~10 minutes; at 400 MHz it boots cold clean. Only ps7_init (FSBL) changes. These must come after
# PCW_UIPARAM_DDR_PARTNO: setting the part number resets the speed to the part's default (533 MHz).
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_FREQ_MHZ 400
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_CL 6
ad_ip_parameter sys_ps7 CONFIG.PCW_UIPARAM_DDR_CWL 5

ad_ip_instance xlconcat sys_concat_intc
ad_ip_parameter sys_concat_intc CONFIG.NUM_PORTS 16

ad_ip_instance proc_sys_reset sys_rstgen
ad_ip_parameter sys_rstgen CONFIG.C_EXT_RST_WIDTH 1

# system reset/clock definitions

# add external spi

ad_ip_instance axi_quad_spi axi_spi
ad_ip_parameter axi_spi CONFIG.C_USE_STARTUP 0
ad_ip_parameter axi_spi CONFIG.C_NUM_SS_BITS 1
ad_ip_parameter axi_spi CONFIG.C_SCK_RATIO 8

ad_connect  sys_cpu_clk sys_ps7/FCLK_CLK0
ad_connect  sys_200m_clk sys_ps7/FCLK_CLK1
ad_connect  sys_cpu_reset sys_rstgen/peripheral_reset
ad_connect  sys_cpu_resetn sys_rstgen/peripheral_aresetn
ad_connect  sys_cpu_clk sys_rstgen/slowest_sync_clk
ad_connect  sys_rstgen/ext_reset_in sys_ps7/FCLK_RESET0_N

# interface connections

ad_connect  ddr sys_ps7/DDR
ad_connect  gpio_i sys_ps7/GPIO_I
ad_connect  gpio_o sys_ps7/GPIO_O
ad_connect  gpio_t sys_ps7/GPIO_T
ad_connect  fixed_io sys_ps7/FIXED_IO

# ps7 spi connections

ad_connect  spi0_csn_2_o sys_ps7/SPI0_SS2_O
ad_connect  spi0_csn_1_o sys_ps7/SPI0_SS1_O
ad_connect  spi0_csn_0_o sys_ps7/SPI0_SS_O
ad_connect  spi0_csn_i sys_ps7/SPI0_SS_I
ad_connect  spi0_clk_i sys_ps7/SPI0_SCLK_I
ad_connect  spi0_clk_o sys_ps7/SPI0_SCLK_O
ad_connect  spi0_sdo_i sys_ps7/SPI0_MOSI_I
ad_connect  spi0_sdo_o sys_ps7/SPI0_MOSI_O
ad_connect  spi0_sdi_i sys_ps7/SPI0_MISO_I

# axi spi connections

ad_connect  sys_cpu_clk  axi_spi/ext_spi_clk
ad_connect  spi_csn_i  axi_spi/ss_i
ad_connect  spi_csn_o  axi_spi/ss_o
ad_connect  spi_clk_i  axi_spi/sck_i
ad_connect  spi_clk_o  axi_spi/sck_o
ad_connect  spi_sdo_i  axi_spi/io0_i
ad_connect  spi_sdo_o  axi_spi/io0_o
ad_connect  spi_sdi_i  axi_spi/io1_i

# interrupts

ad_connect  sys_concat_intc/dout sys_ps7/IRQ_F2P
ad_connect  sys_concat_intc/In15 GND
ad_connect  sys_concat_intc/In14 GND
ad_connect  sys_concat_intc/In13 GND
ad_connect  sys_concat_intc/In12 GND
ad_connect  sys_concat_intc/In11 GND
ad_connect  sys_concat_intc/In10 GND
ad_connect  sys_concat_intc/In9 GND
ad_connect  sys_concat_intc/In8 GND
ad_connect  sys_concat_intc/In7 GND
ad_connect  sys_concat_intc/In6 GND
ad_connect  sys_concat_intc/In5 GND
ad_connect  sys_concat_intc/In4 GND
ad_connect  sys_concat_intc/In3 GND
ad_connect  sys_concat_intc/In2 GND
ad_connect  sys_concat_intc/In1 GND
ad_connect  sys_concat_intc/In0 GND

# iic

create_bd_intf_port -mode Master -vlnv xilinx.com:interface:iic_rtl:1.0 iic_main

ad_ip_instance axi_iic axi_iic_main

ad_connect  iic_main axi_iic_main/iic
ad_cpu_interconnect 0x41600000 axi_iic_main
ad_cpu_interrupt ps-15 mb-15 axi_iic_main/iic2intc_irpt

# ad9361

create_bd_port -dir I rx_clk_in_p
create_bd_port -dir I rx_clk_in_n
create_bd_port -dir I rx_frame_in_p
create_bd_port -dir I rx_frame_in_n
create_bd_port -dir I -from 5 -to 0 rx_data_in_p
create_bd_port -dir I -from 5 -to 0 rx_data_in_n

create_bd_port -dir O tx_clk_out_p
create_bd_port -dir O tx_clk_out_n
create_bd_port -dir O tx_frame_out_p
create_bd_port -dir O tx_frame_out_n
create_bd_port -dir O -from 5 -to 0 tx_data_out_p
create_bd_port -dir O -from 5 -to 0 tx_data_out_n

create_bd_port -dir O enable
create_bd_port -dir O txnrx
create_bd_port -dir I up_enable
create_bd_port -dir I up_txnrx

# ad9361 core(s)

ad_ip_instance axi_ad9361 axi_ad9361
ad_ip_parameter axi_ad9361 CONFIG.ID 0
ad_ip_parameter axi_ad9361 CONFIG.CMOS_OR_LVDS_N 0
ad_ip_parameter axi_ad9361 CONFIG.MODE_1R1T 0
ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 30

# --- SkyPluto_WFM exciter (I2S -> FM -> DAC, Option B direct) --------------
# I2S input on the 3.3V header pins (bank 13). The exciter is the source of
# dac_data_i0/q0 (instead of tx_fir_interpolator). See docs/ in this repository.
create_bd_port -dir I i2s_in_bclk
create_bd_port -dir I i2s_in_lrclk
create_bd_port -dir I i2s_in_data
set skp $ad_hdl_dir/library/skypluto_wfm
add_files -norecurse [list \
  $skp/skypluto_i2s_rx.v $skp/skypluto_sincos.v $skp/skypluto_fm_modulator.v \
  $skp/skypluto_async_fifo.v $skp/skypluto_interp.v $skp/skypluto_uart_hd.v \
  $skp/skypluto_axi_regs.v $skp/skypluto_sigcond.v $skp/skypluto_chanfilt.v $skp/skypluto_wfm_exciter.v \
  $skp/skypluto_async_fifo_bram.v $skp/skypluto_dab_ofdm.v $skp/skypluto_dab_twiddle.vh $skp/skypluto_dab_interp_coefs.vh \
  $skp/skypluto_maskctl.v $skp/skypluto_maskctl_tabs.vh   $skp/data/sine_lut.mem $skp/data/interp_coefs.mem $skp/data/maskctl_sin.mem]
set_property file_type {Verilog Header} [get_files {skypluto_dab_twiddle.vh skypluto_dab_interp_coefs.vh skypluto_maskctl_tabs.vh}]
set_property include_dirs $skp [get_filesets sources_1]
set_property file_type {Memory Initialization Files} [get_files sine_lut.mem]
set_property file_type {Memory Initialization Files} [get_files interp_coefs.mem]
set_property file_type {Memory Initialization Files} [get_files maskctl_sin.mem]
create_bd_cell -type module -reference skypluto_wfm_exciter wfm
ad_connect axi_ad9361/l_clk         wfm/l_clk
ad_connect sys_cpu_resetn           wfm/l_clk_resetn
ad_connect i2s_in_bclk              wfm/i2s_in_bclk
ad_connect i2s_in_lrclk             wfm/i2s_in_lrclk
ad_connect i2s_in_data              wfm/i2s_in_data
ad_connect axi_ad9361/dac_enable_i0 wfm/dac_enable_i0
# AXI-Lite control on the PS interconnect (offset/level/kdev/enable)
ad_connect sys_cpu_clk              wfm/s_axi_aclk
ad_connect sys_cpu_resetn           wfm/s_axi_aresetn
ad_cpu_interconnect 0x7C440000 wfm

# --- half-duplex control-UART (U9 / JP5-9), single-wire ---
create_bd_port -dir O uart_txd
create_bd_port -dir O uart_oe
create_bd_port -dir I uart_rxd
create_bd_cell -type module -reference skypluto_uart_hd uart
ad_connect sys_cpu_clk              uart/s_axi_aclk
ad_connect sys_cpu_resetn           uart/s_axi_aresetn
ad_connect uart_txd                 uart/txd
ad_connect uart_oe                  uart/oe
ad_connect uart_rxd                 uart/rxd
ad_cpu_interconnect 0x7C450000 uart

ad_ip_instance axi_dmac axi_ad9361_dac_dma
ad_ip_parameter axi_ad9361_dac_dma CONFIG.DMA_TYPE_SRC 0
ad_ip_parameter axi_ad9361_dac_dma CONFIG.DMA_TYPE_DEST 1
ad_ip_parameter axi_ad9361_dac_dma CONFIG.CYCLIC 1
ad_ip_parameter axi_ad9361_dac_dma CONFIG.AXI_SLICE_SRC 0
ad_ip_parameter axi_ad9361_dac_dma CONFIG.AXI_SLICE_DEST 0
ad_ip_parameter axi_ad9361_dac_dma CONFIG.DMA_2D_TRANSFER 0
ad_ip_parameter axi_ad9361_dac_dma CONFIG.DMA_DATA_WIDTH_DEST 64

ad_add_interpolation_filter "tx_fir_interpolator" 8 2 1 {61.44} {7.68} \
                             "$ad_hdl_dir/library/util_fir_int/coefile_int.coe"
ad_ip_instance xlslice interp_slice
ad_ip_instance util_upack2 tx_upack

# TX sample nibble -> header GPIO.
#
# The AD9361's DAC is 12 bits and takes dma_data[15:4]; dma_data[3:0] are
# discarded inside the FPGA. tx_gpio_bitmap puts those four otherwise-wasted
# bits on four header pins, in lockstep with the sample that carried them, so
# they can act as a master clock / frame clock / sync line for external
# receivers. Enabled by bit 1 of the DAC core's GP_CONTROL register
# (up_dac_gpio_out, AXI offset 0xBC); bit 0 is already the interpolator
# bypass above.
#
# add_files here rather than via adi_project_files in system_project.tcl:
# this file is sourced from inside adi_project_create, which runs first, so
# the module is not in the fileset yet.
add_files -norecurse $ad_hdl_dir/projects/pluto/tx_gpio_bitmap.v
create_bd_cell -type module -reference tx_gpio_bitmap tx_bitmap

# bit 1 of up_dac_gpio_out = the bit-map enable flag
ad_ip_instance xlslice bitmap_sel [list \
  DIN_WIDTH 32 DIN_FROM 1 DIN_TO 1 DOUT_WIDTH 1]

# the low nibble of the RAW DMA sample, before the interpolator - a FIR mixes
# neighbouring samples together, so the nibble downstream of it would be
# filter output rather than the pattern the user authored
ad_ip_instance xlslice nibble_slice [list \
  DIN_WIDTH 16 DIN_FROM 3 DIN_TO 0 DOUT_WIDTH 4]

# bits 21:18 of the EMIO GPIO, which own the pins when the flag is clear
ad_ip_instance xlslice gpio_bitmap_o [list \
  DIN_WIDTH 22 DIN_FROM 21 DIN_TO 18 DOUT_WIDTH 4]
ad_ip_instance xlslice gpio_bitmap_t [list \
  DIN_WIDTH 22 DIN_FROM 21 DIN_TO 18 DOUT_WIDTH 4]

# "fifo_rd_data just changed", which is what the nibble has to be captured on.
# util_upack2 registers fifo_rd_data and then raises exactly one of
# fifo_rd_valid / fifo_rd_underflow on the cycle the new word is standing at
# its output - valid for a real sample, underflow for the zeros it substitutes
# when the DMA has starved. OR-ing them means the pins carry the low nibble of
# whatever the DAC is being given, including those zeros, with no exceptions to
# write down.
ad_ip_instance util_vector_logic bitmap_valid_or [list \
  C_OPERATION {or} \
  C_SIZE 1]

ad_ip_instance axi_dmac axi_ad9361_adc_dma
ad_ip_parameter axi_ad9361_adc_dma CONFIG.DMA_TYPE_SRC 2
ad_ip_parameter axi_ad9361_adc_dma CONFIG.DMA_TYPE_DEST 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.CYCLIC 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.SYNC_TRANSFER_START 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.AXI_SLICE_SRC 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.AXI_SLICE_DEST 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.DMA_2D_TRANSFER 0
ad_ip_parameter axi_ad9361_adc_dma CONFIG.DMA_DATA_WIDTH_SRC 64
ad_ip_parameter axi_ad9361_adc_dma CONFIG.SYNC_TRANSFER_START {true}

ad_add_decimation_filter "rx_fir_decimator" 8 2 1 {61.44} {61.44} \
                         "$ad_hdl_dir/library/util_fir_int/coefile_int.coe"
ad_ip_instance xlslice decim_slice
ad_ip_instance util_cpack2 cpack

# connections

ad_connect  rx_clk_in_p axi_ad9361/rx_clk_in_p
ad_connect  rx_clk_in_n axi_ad9361/rx_clk_in_n
ad_connect  rx_frame_in_p axi_ad9361/rx_frame_in_p
ad_connect  rx_frame_in_n axi_ad9361/rx_frame_in_n
ad_connect  rx_data_in_p axi_ad9361/rx_data_in_p
ad_connect  rx_data_in_n axi_ad9361/rx_data_in_n
ad_connect  tx_clk_out_p axi_ad9361/tx_clk_out_p
ad_connect  tx_clk_out_n axi_ad9361/tx_clk_out_n
ad_connect  tx_frame_out_p axi_ad9361/tx_frame_out_p
ad_connect  tx_frame_out_n axi_ad9361/tx_frame_out_n
ad_connect  tx_data_out_p axi_ad9361/tx_data_out_p
ad_connect  tx_data_out_n axi_ad9361/tx_data_out_n
ad_connect  enable axi_ad9361/enable
ad_connect  txnrx axi_ad9361/txnrx
ad_connect  up_enable axi_ad9361/up_enable
ad_connect  up_txnrx axi_ad9361/up_txnrx

ad_connect  axi_ad9361/tdd_sync GND
ad_connect  sys_200m_clk axi_ad9361/delay_clk
ad_connect  axi_ad9361/l_clk axi_ad9361/clk

ad_connect axi_ad9361/l_clk rx_fir_decimator/aclk

ad_connect axi_ad9361/adc_valid_i0 rx_fir_decimator/valid_in_0
ad_connect axi_ad9361/adc_enable_i0 rx_fir_decimator/enable_in_0
ad_connect axi_ad9361/adc_data_i0 rx_fir_decimator/data_in_0
ad_connect axi_ad9361/adc_valid_q0 rx_fir_decimator/valid_in_1
ad_connect axi_ad9361/adc_enable_q0 rx_fir_decimator/enable_in_1
ad_connect axi_ad9361/adc_data_q0 rx_fir_decimator/data_in_1

ad_connect axi_ad9361/l_clk cpack/clk
ad_connect axi_ad9361/rst cpack/reset

ad_connect axi_ad9361/adc_enable_i1 cpack/enable_2
ad_connect axi_ad9361/adc_data_i1 cpack/fifo_wr_data_2
ad_connect axi_ad9361/adc_enable_q1 cpack/enable_3
ad_connect axi_ad9361/adc_data_q1 cpack/fifo_wr_data_3

ad_connect cpack/enable_0 rx_fir_decimator/enable_out_0
ad_connect cpack/enable_1 rx_fir_decimator/enable_out_1
# RX1 channels via the WFM exciter: pass-through, or (IMP_CTRL[0]=1) timestamps for the end-to-end impulse measurement (skypluto_wfm_exciter)
ad_connect rx_fir_decimator/data_out_0 wfm/rx1_i_in
ad_connect rx_fir_decimator/data_out_1 wfm/rx1_q_in
ad_connect wfm/rx1_i_out cpack/fifo_wr_data_0
ad_connect wfm/rx1_q_out cpack/fifo_wr_data_1
ad_connect rx_fir_decimator/valid_out_0 cpack/fifo_wr_en

ad_connect axi_ad9361_adc_dma/fifo_wr cpack/packed_fifo_wr
ad_connect axi_ad9361/up_adc_gpio_out decim_slice/Din
ad_connect rx_fir_decimator/active decim_slice/Dout

ad_connect axi_ad9361/l_clk tx_fir_interpolator/aclk

# dac_valid_i0/q0 and dac_enable_i0/q0 are OUTPUTS of the core -> they stay connected to the
# interpolator (harmless). Only dac_data_i0/q0 (core INPUT) comes from the
# WFM exciter instead of the interpolator. In 1R1T wfm delivers IQ continuously on l_clk.
ad_connect axi_ad9361/dac_enable_i0 tx_fir_interpolator/dac_enable_0
ad_connect axi_ad9361/dac_valid_i0 tx_fir_interpolator/dac_valid_0
ad_connect axi_ad9361/dac_data_i0 wfm/i_out
ad_connect axi_ad9361/dac_enable_q0 tx_fir_interpolator/dac_enable_1
ad_connect axi_ad9361/dac_valid_q0 tx_fir_interpolator/dac_valid_1
ad_connect axi_ad9361/dac_data_q0 wfm/q_out
# DRM+: the ARM streams I/Q through the stock DMA path (axi_dmac -> tx_upack -> tx_fir_interpolator, which passes the data on at the
# 3.072 MS/s sample rate); the exciter takes it instead of its OFDM block when 0x64 bit 4 is set
ad_connect tx_fir_interpolator/data_out_0 wfm/dma_i
ad_connect tx_fir_interpolator/data_out_1 wfm/dma_q

ad_connect  axi_ad9361/l_clk tx_upack/clk
ad_connect  axi_ad9361/rst tx_upack/reset

ad_connect  tx_upack/fifo_rd_data_0  tx_fir_interpolator/data_in_0
ad_connect  tx_upack/enable_0  tx_fir_interpolator/enable_out_0
ad_connect  tx_upack/fifo_rd_data_1  tx_fir_interpolator/data_in_1
ad_connect  tx_upack/enable_1  tx_fir_interpolator/enable_out_1

ad_connect axi_ad9361/dac_enable_i1 tx_upack/enable_2
ad_connect axi_ad9361/dac_data_i1 wfm/i_out
ad_connect axi_ad9361/dac_enable_q1 tx_upack/enable_3
ad_connect axi_ad9361/dac_data_q1 wfm/q_out

ad_connect tx_upack/s_axis  axi_ad9361_dac_dma/m_axis

ad_ip_instance util_vector_logic logic_or [list \
  C_OPERATION {or} \
  C_SIZE 1]

ad_connect  logic_or/Op1  tx_fir_interpolator/valid_out_0
ad_connect  logic_or/Op2  axi_ad9361/dac_valid_i1
ad_connect  logic_or/Res  tx_upack/fifo_rd_en
ad_connect  tx_upack/fifo_rd_underflow axi_ad9361/dac_dunf

ad_connect axi_ad9361/up_dac_gpio_out interp_slice/Din
ad_connect  tx_fir_interpolator/active interp_slice/Dout

# TX sample nibble -> header GPIO. fifo_rd_data_0 is channel-0 I straight out
# of the unpacker; fifo_rd_data_1 is Q, the hook for a future I+Q widening.
#
# The strobe is NOT fifo_rd_en (logic_or/Res). fifo_rd_en is the REQUEST for a
# sample; util_upack2 registers fifo_rd_data, so the requested word only
# reaches the output on the following clock. Capturing on fifo_rd_en would
# latch the previous sample, one behind the DAC forever. fifo_rd_valid /
# fifo_rd_underflow are the registered pair that go high with the data, which
# is why they are OR-ed together above.
#
# Capturing on a per-sample strobe at all, rather than on l_clk, is the other
# half of this: in 2R2T mode a sample arrives only every second l_clk, and
# capturing on the clock would silently double the rate of every authored
# pattern.
ad_connect axi_ad9361/l_clk tx_bitmap/clk
ad_connect axi_ad9361/rst tx_bitmap/rst
ad_connect tx_upack/fifo_rd_data_0 nibble_slice/Din
ad_connect nibble_slice/Dout tx_bitmap/sample_in
ad_connect tx_upack/fifo_rd_valid bitmap_valid_or/Op1
ad_connect tx_upack/fifo_rd_underflow bitmap_valid_or/Op2
ad_connect bitmap_valid_or/Res tx_bitmap/valid_in
ad_connect axi_ad9361/up_dac_gpio_out bitmap_sel/Din
ad_connect bitmap_sel/Dout tx_bitmap/flag
ad_connect sys_ps7/GPIO_O gpio_bitmap_o/Din
ad_connect sys_ps7/GPIO_T gpio_bitmap_t/Din
ad_connect gpio_bitmap_o/Dout tx_bitmap/gpio_o_in
ad_connect gpio_bitmap_t/Dout tx_bitmap/gpio_t_in
ad_connect tx_bitmap/pin_o sample_gpio_o
ad_connect tx_bitmap/pin_t sample_gpio_t

ad_connect  axi_ad9361/l_clk axi_ad9361_adc_dma/fifo_wr_clk
ad_connect  axi_ad9361/l_clk axi_ad9361_dac_dma/m_axis_aclk
ad_connect  cpack/fifo_wr_overflow axi_ad9361/adc_dovf


# interconnects

ad_cpu_interconnect 0x79020000 axi_ad9361
ad_cpu_interconnect 0x7C400000 axi_ad9361_adc_dma
ad_cpu_interconnect 0x7C420000 axi_ad9361_dac_dma
ad_cpu_interconnect 0x7C430000 axi_spi

ad_ip_parameter sys_ps7 CONFIG.PCW_USE_S_AXI_HP1 {1}
ad_connect sys_cpu_clk sys_ps7/S_AXI_HP1_ACLK
ad_connect axi_ad9361_adc_dma/m_dest_axi sys_ps7/S_AXI_HP1

create_bd_addr_seg -range 0x40000000 -offset 0x00000000 \
                    [get_bd_addr_spaces axi_ad9361_adc_dma/m_dest_axi] \
                    [get_bd_addr_segs sys_ps7/S_AXI_HP1/HP1_DDR_LOWOCM] \
                    SEG_sys_ps7_HP1_DDR_LOWOCM

ad_ip_parameter sys_ps7 CONFIG.PCW_USE_S_AXI_HP2 {1}
ad_connect sys_cpu_clk sys_ps7/S_AXI_HP2_ACLK
ad_connect axi_ad9361_dac_dma/m_src_axi sys_ps7/S_AXI_HP2

create_bd_addr_seg -range 0x40000000 -offset 0x00000000 \
                    [get_bd_addr_spaces axi_ad9361_dac_dma/m_src_axi] \
                    [get_bd_addr_segs sys_ps7/S_AXI_HP2/HP2_DDR_LOWOCM] \
                    SEG_sys_ps7_HP2_DDR_LOWOCM

ad_connect sys_cpu_clk axi_ad9361_dac_dma/m_src_axi_aclk
ad_connect sys_cpu_clk axi_ad9361_adc_dma/m_dest_axi_aclk
ad_connect sys_cpu_resetn axi_ad9361_adc_dma/m_dest_axi_aresetn
ad_connect sys_cpu_resetn axi_ad9361_dac_dma/m_src_axi_aresetn

# interrupts

ad_cpu_interrupt ps-13 mb-13 axi_ad9361_adc_dma/irq
ad_cpu_interrupt ps-12 mb-12 axi_ad9361_dac_dma/irq
ad_cpu_interrupt ps-11 mb-11 axi_spi/ip2intc_irpt

