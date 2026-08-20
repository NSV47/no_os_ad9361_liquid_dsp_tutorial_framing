/***************************************************************************//**
 *   @file   ad9361/src/main.c
 *   @brief  Implementation of Main Function.
 *   @author DBogdan (dragos.bogdan@analog.com)
********************************************************************************
 * Copyright 2013(c) Analog Devices, Inc.
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *  - Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  - Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *  - Neither the name of Analog Devices, Inc. nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *  - The use of this software may or may not infringe the patent rights
 *    of one or more patent holders.  This license does not release you
 *    from the requirement that you obtain separate licenses from these
 *    patent holders to use this software.
 *  - Use of the software either in source or binary form, must be run
 *    on or directly connected to an Analog Devices Inc. component.
 *
 * THIS SOFTWARE IS PROVIDED BY ANALOG DEVICES "AS IS" AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, NON-INFRINGEMENT,
 * MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL ANALOG DEVICES BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, INTELLECTUAL PROPERTY RIGHTS, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*******************************************************************************/
#define XILINX_PLATFORM
#define ADC_DMA_EXAMPLE
// #define ADC_DMA_IRQ_EXAMPLE
#define DAC_DMA_EXAMPLE
/******************************************************************************/
/***************************** Include Files **********************************/
/******************************************************************************/
#include <inttypes.h>
#include "app_config.h"
#include "ad9361_api.h"
#include "parameters.h"
#include "no_os_spi.h"
#include "no_os_gpio.h"
#include "no_os_delay.h"
#ifdef XILINX_PLATFORM
#include <xparameters.h>
#include <xil_cache.h>
#include "spi_extra.h"
#include "gpio_extra.h"
#include "no_os_irq.h"
#endif
#ifdef LINUX_PLATFORM
#include "linux_spi.h"
#include "linux_gpio.h"
#else
#include "irq_extra.h"
#endif //LINUX

#include "axi_adc_core.h"
#include "axi_dac_core.h"
#include "axi_dmac.h"
#include "no_os_error.h"

#ifdef IIO_SUPPORT

#include "iio_axi_adc.h"
#include "iio_axi_dac.h"
#include "iio_ad9361.h"
#include "no_os_uart.h"
#include "iio_app.h"

#ifdef XILINX_PLATFORM
#include "uart_extra.h"
#include "xil_cache.h"
#endif //XILINX

#if defined LINUX_PLATFORM || defined GENERIC_PLATFORM
static uint8_t in_buff[MAX_SIZE_BASE_ADDR];
static uint8_t out_buff[MAX_SIZE_BASE_ADDR];
#endif

#endif // IIO_SUPPORT

#ifdef DAC_DMA_EXAMPLE
#include <string.h>
#endif

#include "liquid.h"

#include "xil_printf.h"
#include <stdio.h>
#include "xscugic.h"
#include "xscutimer.h"
#include "xuartps.h"

#include "../include/control_uart.h"
/******************************************************************************/
/************************ Variables Definitions *******************************/
/******************************************************************************/


//#define ADC_DMA_IRQ_EXAMPLE

#define FRAME_LEN LIQUID_FRAME64_LEN  // 1440

#if defined(DAC_DMA_EXAMPLE) || defined(IIO_SUPPORT)
// uint32_t dac_buffer[DAC_BUFFER_SAMPLES] __attribute__ ((aligned));
uint32_t dac_buffer[LIQUID_FRAME64_LEN*2] __attribute__ ((aligned));
uint16_t adc_buffer[ADC_BUFFER_SAMPLES * ADC_CHANNELS] __attribute__ ((
			aligned));
#endif

#define AD9361_ADC_DAC_BYTES_PER_SAMPLE 2

#ifdef XILINX_PLATFORM
struct xil_spi_init_param xil_spi_param = {
#ifdef PLATFORM_MB
	.type = SPI_PL,
#else
	.type = SPI_PS,
#endif
	.flags = 0
};

struct xil_gpio_init_param xil_gpio_param = {
#ifdef PLATFORM_MB
	.type = GPIO_PL,
#else
	.type = GPIO_PS,
#endif
	.device_id = GPIO_DEVICE_ID
};

#define GPIO_OPS	&xil_gpio_ops
#define SPI_OPS		&xil_spi_ops
#define GPIO_PARAM	&xil_gpio_param
#define SPI_PARAM	&xil_spi_param
#endif

#ifdef GENERIC_PLATFORM
#define GPIO_OPS	&generic_gpio_ops
#define SPI_OPS		&generic_spi_ops
#define GPIO_PARAM	NULL
#define SPI_PARAM	NULL
#endif
#ifdef XILINX_PLATFORM
#endif
#ifdef LINUX_PLATFORM
#define GPIO_OPS	&linux_gpio_ops
#define SPI_OPS		&linux_spi_ops
#define GPIO_PARAM	NULL
#define SPI_PARAM	NULL
#endif

struct axi_adc_init rx_adc_init = {
	"cf-ad9361-lpc",
	RX_CORE_BASEADDR,
	4
};
struct axi_dac_init tx_dac_init = {
	"cf-ad9361-dds-core-lpc",
	TX_CORE_BASEADDR,
	4,
	NULL
};
struct axi_dmac_init rx_dmac_init = {
	"rx_dmac",
	CF_AD9361_RX_DMA_BASEADDR,
#ifdef ADC_DMA_IRQ_EXAMPLE
	IRQ_ENABLED
#else
	IRQ_DISABLED
#endif
};
struct axi_dmac *rx_dmac;
struct axi_dmac_init tx_dmac_init = {
	"tx_dmac",
	CF_AD9361_TX_DMA_BASEADDR,
#ifdef ADC_DMA_IRQ_EXAMPLE
	IRQ_ENABLED
#else
	IRQ_DISABLED
#endif
};
struct axi_dmac *tx_dmac;

AD9361_InitParam default_init_param = {
	/* Device selection */
	ID_AD9361,	// dev_sel
	/* Reference Clock */
	40000000UL,	//reference_clk_rate
	/* Base Configuration */
	1,		//two_rx_two_tx_mode_enable *** adi,2rx-2tx-mode-enable
	1,		//one_rx_one_tx_mode_use_rx_num *** adi,1rx-1tx-mode-use-rx-num
	1,		//one_rx_one_tx_mode_use_tx_num *** adi,1rx-1tx-mode-use-tx-num
	0,		//frequency_division_duplex_mode_enable *** adi,frequency-division-duplex-mode-enable
	0,		//frequency_division_duplex_independent_mode_enable *** adi,frequency-division-duplex-independent-mode-enable
	0,		//tdd_use_dual_synth_mode_enable *** adi,tdd-use-dual-synth-mode-enable
	0,		//tdd_skip_vco_cal_enable *** adi,tdd-skip-vco-cal-enable
	0,		//tx_fastlock_delay_ns *** adi,tx-fastlock-delay-ns
	0,		//rx_fastlock_delay_ns *** adi,rx-fastlock-delay-ns
	0,		//rx_fastlock_pincontrol_enable *** adi,rx-fastlock-pincontrol-enable
	0,		//tx_fastlock_pincontrol_enable *** adi,tx-fastlock-pincontrol-enable
	0,		//external_rx_lo_enable *** adi,external-rx-lo-enable
	0,		//external_tx_lo_enable *** adi,external-tx-lo-enable
	5,		//dc_offset_tracking_update_event_mask *** adi,dc-offset-tracking-update-event-mask
	6,		//dc_offset_attenuation_high_range *** adi,dc-offset-attenuation-high-range
	5,		//dc_offset_attenuation_low_range *** adi,dc-offset-attenuation-low-range
	0x28,	//dc_offset_count_high_range *** adi,dc-offset-count-high-range
	0x32,	//dc_offset_count_low_range *** adi,dc-offset-count-low-range
	0,		//split_gain_table_mode_enable *** adi,split-gain-table-mode-enable
	MAX_SYNTH_FREF,	//trx_synthesizer_target_fref_overwrite_hz *** adi,trx-synthesizer-target-fref-overwrite-hz
	0,		// qec_tracking_slow_mode_enable *** adi,qec-tracking-slow-mode-enable
	/* ENSM Control */
	0,		//ensm_enable_pin_pulse_mode_enable *** adi,ensm-enable-pin-pulse-mode-enable
	0,		//ensm_enable_txnrx_control_enable *** adi,ensm-enable-txnrx-control-enable
	/* LO Control */
	433920000UL,	//rx_synthesizer_frequency_hz *** adi,rx-synthesizer-frequency-hz
	433920000UL,	//tx_synthesizer_frequency_hz *** adi,tx-synthesizer-frequency-hz
	1,				//tx_lo_powerdown_managed_enable *** adi,tx-lo-powerdown-managed-enable
	/* Rate & BW Control */
	{983040000, 245760000, 122880000, 61440000, 30720000, 30720000},// rx_path_clock_frequencies[6] *** adi,rx-path-clock-frequencies
	{983040000, 122880000, 122880000, 61440000, 30720000, 30720000},// tx_path_clock_frequencies[6] *** adi,tx-path-clock-frequencies
	18000000,//rf_rx_bandwidth_hz *** adi,rf-rx-bandwidth-hz
	18000000,//rf_tx_bandwidth_hz *** adi,rf-tx-bandwidth-hz
	/* RF Port Control */
	0,		//rx_rf_port_input_select *** adi,rx-rf-port-input-select
	0,		//tx_rf_port_input_select *** adi,tx-rf-port-input-select
	/* TX Attenuation Control */
	10000,	//tx_attenuation_mdB *** adi,tx-attenuation-mdB                             // 10000
	0,		//update_tx_gain_in_alert_enable *** adi,update-tx-gain-in-alert-enable
	/* Reference Clock Control */
	0,		//xo_disable_use_ext_refclk_enable *** adi,xo-disable-use-ext-refclk-enable
	{8, 5920},	//dcxo_coarse_and_fine_tune[2] *** adi,dcxo-coarse-and-fine-tune
	CLKOUT_DISABLE,	//clk_output_mode_select *** adi,clk-output-mode-select
	/* Gain Control */
	2,		//gc_rx1_mode *** adi,gc-rx1-mode
	2,		//gc_rx2_mode *** adi,gc-rx2-mode
	58,		//gc_adc_large_overload_thresh *** adi,gc-adc-large-overload-thresh
	4,		//gc_adc_ovr_sample_size *** adi,gc-adc-ovr-sample-size
	47,		//gc_adc_small_overload_thresh *** adi,gc-adc-small-overload-thresh
	8192,	//gc_dec_pow_measurement_duration *** adi,gc-dec-pow-measurement-duration
	0,		//gc_dig_gain_enable *** adi,gc-dig-gain-enable
	800,	//gc_lmt_overload_high_thresh *** adi,gc-lmt-overload-high-thresh
	704,	//gc_lmt_overload_low_thresh *** adi,gc-lmt-overload-low-thresh
	24,		//gc_low_power_thresh *** adi,gc-low-power-thresh
	15,		//gc_max_dig_gain *** adi,gc-max-dig-gain
	0,		//gc_use_rx_fir_out_for_dec_pwr_meas_enable *** adi,gc-use-rx-fir-out-for-dec-pwr-meas-enable
	/* Gain MGC Control */
	2,		//mgc_dec_gain_step *** adi,mgc-dec-gain-step
	2,		//mgc_inc_gain_step *** adi,mgc-inc-gain-step
	0,		//mgc_rx1_ctrl_inp_enable *** adi,mgc-rx1-ctrl-inp-enable
	0,		//mgc_rx2_ctrl_inp_enable *** adi,mgc-rx2-ctrl-inp-enable
	0,		//mgc_split_table_ctrl_inp_gain_mode *** adi,mgc-split-table-ctrl-inp-gain-mode
	/* Gain AGC Control */
	10,		//agc_adc_large_overload_exceed_counter *** adi,agc-adc-large-overload-exceed-counter
	2,		//agc_adc_large_overload_inc_steps *** adi,agc-adc-large-overload-inc-steps
	0,		//agc_adc_lmt_small_overload_prevent_gain_inc_enable *** adi,agc-adc-lmt-small-overload-prevent-gain-inc-enable
	10,		//agc_adc_small_overload_exceed_counter *** adi,agc-adc-small-overload-exceed-counter
	4,		//agc_dig_gain_step_size *** adi,agc-dig-gain-step-size
	3,		//agc_dig_saturation_exceed_counter *** adi,agc-dig-saturation-exceed-counter
	1000,	// agc_gain_update_interval_us *** adi,agc-gain-update-interval-us
	0,		//agc_immed_gain_change_if_large_adc_overload_enable *** adi,agc-immed-gain-change-if-large-adc-overload-enable
	0,		//agc_immed_gain_change_if_large_lmt_overload_enable *** adi,agc-immed-gain-change-if-large-lmt-overload-enable
	10,		//agc_inner_thresh_high *** adi,agc-inner-thresh-high
	1,		//agc_inner_thresh_high_dec_steps *** adi,agc-inner-thresh-high-dec-steps
	12,		//agc_inner_thresh_low *** adi,agc-inner-thresh-low
	1,		//agc_inner_thresh_low_inc_steps *** adi,agc-inner-thresh-low-inc-steps
	10,		//agc_lmt_overload_large_exceed_counter *** adi,agc-lmt-overload-large-exceed-counter
	2,		//agc_lmt_overload_large_inc_steps *** adi,agc-lmt-overload-large-inc-steps
	10,		//agc_lmt_overload_small_exceed_counter *** adi,agc-lmt-overload-small-exceed-counter
	5,		//agc_outer_thresh_high *** adi,agc-outer-thresh-high
	2,		//agc_outer_thresh_high_dec_steps *** adi,agc-outer-thresh-high-dec-steps
	18,		//agc_outer_thresh_low *** adi,agc-outer-thresh-low
	2,		//agc_outer_thresh_low_inc_steps *** adi,agc-outer-thresh-low-inc-steps
	1,		//agc_attack_delay_extra_margin_us; *** adi,agc-attack-delay-extra-margin-us
	0,		//agc_sync_for_gain_counter_enable *** adi,agc-sync-for-gain-counter-enable
	/* Fast AGC */
	64,		//fagc_dec_pow_measuremnt_duration ***  adi,fagc-dec-pow-measurement-duration
	260,	//fagc_state_wait_time_ns ***  adi,fagc-state-wait-time-ns
	/* Fast AGC - Low Power */
	0,		//fagc_allow_agc_gain_increase ***  adi,fagc-allow-agc-gain-increase-enable
	5,		//fagc_lp_thresh_increment_time ***  adi,fagc-lp-thresh-increment-time
	1,		//fagc_lp_thresh_increment_steps ***  adi,fagc-lp-thresh-increment-steps
	/* Fast AGC - Lock Level (Lock Level is set via slow AGC inner high threshold) */
	1,		//fagc_lock_level_lmt_gain_increase_en ***  adi,fagc-lock-level-lmt-gain-increase-enable
	5,		//fagc_lock_level_gain_increase_upper_limit ***  adi,fagc-lock-level-gain-increase-upper-limit
	/* Fast AGC - Peak Detectors and Final Settling */
	1,		//fagc_lpf_final_settling_steps ***  adi,fagc-lpf-final-settling-steps
	1,		//fagc_lmt_final_settling_steps ***  adi,fagc-lmt-final-settling-steps
	3,		//fagc_final_overrange_count ***  adi,fagc-final-overrange-count
	/* Fast AGC - Final Power Test */
	0,		//fagc_gain_increase_after_gain_lock_en ***  adi,fagc-gain-increase-after-gain-lock-enable
	/* Fast AGC - Unlocking the Gain */
	0,		//fagc_gain_index_type_after_exit_rx_mode ***  adi,fagc-gain-index-type-after-exit-rx-mode
	1,		//fagc_use_last_lock_level_for_set_gain_en ***  adi,fagc-use-last-lock-level-for-set-gain-enable
	1,		//fagc_rst_gla_stronger_sig_thresh_exceeded_en ***  adi,fagc-rst-gla-stronger-sig-thresh-exceeded-enable
	5,		//fagc_optimized_gain_offset ***  adi,fagc-optimized-gain-offset
	10,		//fagc_rst_gla_stronger_sig_thresh_above_ll ***  adi,fagc-rst-gla-stronger-sig-thresh-above-ll
	1,		//fagc_rst_gla_engergy_lost_sig_thresh_exceeded_en ***  adi,fagc-rst-gla-engergy-lost-sig-thresh-exceeded-enable
	1,		//fagc_rst_gla_engergy_lost_goto_optim_gain_en ***  adi,fagc-rst-gla-engergy-lost-goto-optim-gain-enable
	10,		//fagc_rst_gla_engergy_lost_sig_thresh_below_ll ***  adi,fagc-rst-gla-engergy-lost-sig-thresh-below-ll
	8,		//fagc_energy_lost_stronger_sig_gain_lock_exit_cnt ***  adi,fagc-energy-lost-stronger-sig-gain-lock-exit-cnt
	1,		//fagc_rst_gla_large_adc_overload_en ***  adi,fagc-rst-gla-large-adc-overload-enable
	1,		//fagc_rst_gla_large_lmt_overload_en ***  adi,fagc-rst-gla-large-lmt-overload-enable
	0,		//fagc_rst_gla_en_agc_pulled_high_en ***  adi,fagc-rst-gla-en-agc-pulled-high-enable
	0,		//fagc_rst_gla_if_en_agc_pulled_high_mode ***  adi,fagc-rst-gla-if-en-agc-pulled-high-mode
	64,		//fagc_power_measurement_duration_in_state5 ***  adi,fagc-power-measurement-duration-in-state5
	2,		//fagc_large_overload_inc_steps *** adi,fagc-adc-large-overload-inc-steps
	/* RSSI Control */
	1,		//rssi_delay *** adi,rssi-delay
	1000,	//rssi_duration *** adi,rssi-duration
	3,		//rssi_restart_mode *** adi,rssi-restart-mode
	0,		//rssi_unit_is_rx_samples_enable *** adi,rssi-unit-is-rx-samples-enable
	1,		//rssi_wait *** adi,rssi-wait
	/* Aux ADC Control */
	256,	//aux_adc_decimation *** adi,aux-adc-decimation
	40000000UL,	//aux_adc_rate *** adi,aux-adc-rate
	/* AuxDAC Control */
	1,		//aux_dac_manual_mode_enable ***  adi,aux-dac-manual-mode-enable
	0,		//aux_dac1_default_value_mV ***  adi,aux-dac1-default-value-mV
	0,		//aux_dac1_active_in_rx_enable ***  adi,aux-dac1-active-in-rx-enable
	0,		//aux_dac1_active_in_tx_enable ***  adi,aux-dac1-active-in-tx-enable
	0,		//aux_dac1_active_in_alert_enable ***  adi,aux-dac1-active-in-alert-enable
	0,		//aux_dac1_rx_delay_us ***  adi,aux-dac1-rx-delay-us
	0,		//aux_dac1_tx_delay_us ***  adi,aux-dac1-tx-delay-us
	0,		//aux_dac2_default_value_mV ***  adi,aux-dac2-default-value-mV
	0,		//aux_dac2_active_in_rx_enable ***  adi,aux-dac2-active-in-rx-enable
	0,		//aux_dac2_active_in_tx_enable ***  adi,aux-dac2-active-in-tx-enable
	0,		//aux_dac2_active_in_alert_enable ***  adi,aux-dac2-active-in-alert-enable
	0,		//aux_dac2_rx_delay_us ***  adi,aux-dac2-rx-delay-us
	0,		//aux_dac2_tx_delay_us ***  adi,aux-dac2-tx-delay-us
	/* Temperature Sensor Control */
	256,	//temp_sense_decimation *** adi,temp-sense-decimation
	1000,	//temp_sense_measurement_interval_ms *** adi,temp-sense-measurement-interval-ms
	0xCE,	//temp_sense_offset_signed *** adi,temp-sense-offset-signed
	1,		//temp_sense_periodic_measurement_enable *** adi,temp-sense-periodic-measurement-enable
	/* Control Out Setup */
	0xFF,	//ctrl_outs_enable_mask *** adi,ctrl-outs-enable-mask
	0,		//ctrl_outs_index *** adi,ctrl-outs-index
	/* External LNA Control */
	0,		//elna_settling_delay_ns *** adi,elna-settling-delay-ns
	0,		//elna_gain_mdB *** adi,elna-gain-mdB
	0,		//elna_bypass_loss_mdB *** adi,elna-bypass-loss-mdB
	0,		//elna_rx1_gpo0_control_enable *** adi,elna-rx1-gpo0-control-enable
	0,		//elna_rx2_gpo1_control_enable *** adi,elna-rx2-gpo1-control-enable
	0,		//elna_gaintable_all_index_enable *** adi,elna-gaintable-all-index-enable
	/* Digital Interface Control */
	0,		//digital_interface_tune_skip_mode *** adi,digital-interface-tune-skip-mode
	0,		//digital_interface_tune_fir_disable *** adi,digital-interface-tune-fir-disable
	1,		//pp_tx_swap_enable *** adi,pp-tx-swap-enable
	1,		//pp_rx_swap_enable *** adi,pp-rx-swap-enable
	0,		//tx_channel_swap_enable *** adi,tx-channel-swap-enable
	0,		//rx_channel_swap_enable *** adi,rx-channel-swap-enable
	1,		//rx_frame_pulse_mode_enable *** adi,rx-frame-pulse-mode-enable
	0,		//two_t_two_r_timing_enable *** adi,2t2r-timing-enable
	0,		//invert_data_bus_enable *** adi,invert-data-bus-enable
	0,		//invert_data_clk_enable *** adi,invert-data-clk-enable
	0,		//fdd_alt_word_order_enable *** adi,fdd-alt-word-order-enable
	0,		//invert_rx_frame_enable *** adi,invert-rx-frame-enable
	0,		//fdd_rx_rate_2tx_enable *** adi,fdd-rx-rate-2tx-enable
	0,		//swap_ports_enable *** adi,swap-ports-enable
	0,		//single_data_rate_enable *** adi,single-data-rate-enable
	1,		//lvds_mode_enable *** adi,lvds-mode-enable
	0,		//half_duplex_mode_enable *** adi,half-duplex-mode-enable
	0,		//single_port_mode_enable *** adi,single-port-mode-enable
	0,		//full_port_enable *** adi,full-port-enable
	0,		//full_duplex_swap_bits_enable *** adi,full-duplex-swap-bits-enable
	0,		//delay_rx_data *** adi,delay-rx-data
	0,		//rx_data_clock_delay *** adi,rx-data-clock-delay
	4,		//rx_data_delay *** adi,rx-data-delay
	7,		//tx_fb_clock_delay *** adi,tx-fb-clock-delay
	0,		//tx_data_delay *** adi,tx-data-delay
#ifdef ALTERA_PLATFORM
	300,	//lvds_bias_mV *** adi,lvds-bias-mV
#else
	150,	//lvds_bias_mV *** adi,lvds-bias-mV
#endif
	1,		//lvds_rx_onchip_termination_enable *** adi,lvds-rx-onchip-termination-enable
	0,		//rx1rx2_phase_inversion_en *** adi,rx1-rx2-phase-inversion-enable
	0xFF,	//lvds_invert1_control *** adi,lvds-invert1-control
	0x0F,	//lvds_invert2_control *** adi,lvds-invert2-control
	/* GPO Control */
	0,		//gpo_manual_mode_enable *** adi,gpo-manual-mode-enable
	0,		//gpo_manual_mode_enable_mask *** adi,gpo-manual-mode-enable-mask
	0,		//gpo0_inactive_state_high_enable *** adi,gpo0-inactive-state-high-enable
	0,		//gpo1_inactive_state_high_enable *** adi,gpo1-inactive-state-high-enable
	0,		//gpo2_inactive_state_high_enable *** adi,gpo2-inactive-state-high-enable
	0,		//gpo3_inactive_state_high_enable *** adi,gpo3-inactive-state-high-enable
	0,		//gpo0_slave_rx_enable *** adi,gpo0-slave-rx-enable
	0,		//gpo0_slave_tx_enable *** adi,gpo0-slave-tx-enable
	0,		//gpo1_slave_rx_enable *** adi,gpo1-slave-rx-enable
	0,		//gpo1_slave_tx_enable *** adi,gpo1-slave-tx-enable
	0,		//gpo2_slave_rx_enable *** adi,gpo2-slave-rx-enable
	0,		//gpo2_slave_tx_enable *** adi,gpo2-slave-tx-enable
	0,		//gpo3_slave_rx_enable *** adi,gpo3-slave-rx-enable
	0,		//gpo3_slave_tx_enable *** adi,gpo3-slave-tx-enable
	0,		//gpo0_rx_delay_us *** adi,gpo0-rx-delay-us
	0,		//gpo0_tx_delay_us *** adi,gpo0-tx-delay-us
	0,		//gpo1_rx_delay_us *** adi,gpo1-rx-delay-us
	0,		//gpo1_tx_delay_us *** adi,gpo1-tx-delay-us
	0,		//gpo2_rx_delay_us *** adi,gpo2-rx-delay-us
	0,		//gpo2_tx_delay_us *** adi,gpo2-tx-delay-us
	0,		//gpo3_rx_delay_us *** adi,gpo3-rx-delay-us
	0,		//gpo3_tx_delay_us *** adi,gpo3-tx-delay-us
	/* Tx Monitor Control */
	37000,	//low_high_gain_threshold_mdB *** adi,txmon-low-high-thresh
	0,		//low_gain_dB *** adi,txmon-low-gain
	24,		//high_gain_dB *** adi,txmon-high-gain
	0,		//tx_mon_track_en *** adi,txmon-dc-tracking-enable
	0,		//one_shot_mode_en *** adi,txmon-one-shot-mode-enable
	511,	//tx_mon_delay *** adi,txmon-delay
	8192,	//tx_mon_duration *** adi,txmon-duration
	2,		//tx1_mon_front_end_gain *** adi,txmon-1-front-end-gain
	2,		//tx2_mon_front_end_gain *** adi,txmon-2-front-end-gain
	48,		//tx1_mon_lo_cm *** adi,txmon-1-lo-cm
	48,		//tx2_mon_lo_cm *** adi,txmon-2-lo-cm
	/* GPIO definitions */
	{
		.number = -1,
		.platform_ops = GPIO_OPS,
		.extra = GPIO_PARAM
	},		//gpio_resetb *** reset-gpios
	/* MCS Sync */
	{
		.number = -1,
		.platform_ops = GPIO_OPS,
		.extra = GPIO_PARAM
	},		//gpio_sync *** sync-gpios

	{
		.number = -1,
		.platform_ops = GPIO_OPS,
		.extra = GPIO_PARAM
	},		//gpio_cal_sw1 *** cal-sw1-gpios

	{
		.number = -1,
		.platform_ops = GPIO_OPS,
		.extra = GPIO_PARAM
	},		//gpio_cal_sw2 *** cal-sw2-gpios

	{
		.device_id = SPI_DEVICE_ID,
		.mode = NO_OS_SPI_MODE_1,
		.chip_select = SPI_CS,
		.platform_ops = SPI_OPS,
		.extra = SPI_PARAM
	},

	/* External LO clocks */
	NULL,	//(*ad9361_rfpll_ext_recalc_rate)()
	NULL,	//(*ad9361_rfpll_ext_round_rate)()
	NULL,	//(*ad9361_rfpll_ext_set_rate)()
#ifndef AXI_ADC_NOT_PRESENT
	&rx_adc_init,	// *rx_adc_init
	&tx_dac_init,   // *tx_dac_init
#endif
};

AD9361_RXFIRConfig rx_fir_config = {	// BPF PASSBAND 3/20 fs to 1/4 fs
	3, // rx
	0, // rx_gain
	1, // rx_dec
	{
		-4, -6, -37, 35, 186, 86, -284, -315,
			107, 219, -4, 271, 558, -307, -1182, -356,
			658, 157, 207, 1648, 790, -2525, -2553, 748,
			865, -476, 3737, 6560, -3583, -14731, -5278, 14819,
			14819, -5278, -14731, -3583, 6560, 3737, -476, 865,
			748, -2553, -2525, 790, 1648, 207, 157, 658,
			-356, -1182, -307, 558, 271, -4, 219, 107,
			-315, -284, 86, 186, 35, -37, -6, -4,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0
		}, // rx_coef[128]
	64, // rx_coef_size
	{0, 0, 0, 0, 0, 0}, //rx_path_clks[6]
	0 // rx_bandwidth
};

AD9361_TXFIRConfig tx_fir_config = {	// BPF PASSBAND 3/20 fs to 1/4 fs
	3, // tx
	-6, // tx_gain
	1, // tx_int
	{
		-4, -6, -37, 35, 186, 86, -284, -315,
			107, 219, -4, 271, 558, -307, -1182, -356,
			658, 157, 207, 1648, 790, -2525, -2553, 748,
			865, -476, 3737, 6560, -3583, -14731, -5278, 14819,
			14819, -5278, -14731, -3583, 6560, 3737, -476, 865,
			748, -2553, -2525, 790, 1648, 207, 157, 658,
			-356, -1182, -307, 558, 271, -4, 219, 107,
			-315, -284, 86, 186, 35, -37, -6, -4,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0,
			0, 0, 0, 0, 0, 0, 0, 0
		}, // tx_coef[128]
	64, // tx_coef_size
	{0, 0, 0, 0, 0, 0}, // tx_path_clks[6]
	0 // tx_bandwidth
};
struct ad9361_rf_phy *ad9361_phy;
#ifdef FMCOMMS5
struct ad9361_rf_phy *ad9361_phy_b;
#endif

//-----------------------------------------------------------------------
void init_sec_stage();

// SCU timer settings
#define SCU_TIMER_VALUE		(0x00000D05) // 10us @ 667MHz/2

// Interrupt settings
#define SCU_TIMER_INTR_PRI	(0xA0)
#define SCU_TIMER_INTR_TRIG	(0x01)

#define UART_INTR_PRI		(0xB0)
#define UART_INTR_TRIG		(0x01)

//------------------------------------
#define LENGHT  32
//------------------------------------

/*-------------------------------*/
/* Driver instances and pointers */
/*-------------------------------*/
static XScuTimer SCUTimer;
static XScuTimer *p_XScuTimer = &SCUTimer;

static XUartPs uart1;
static XUartPs *p_Uart = &uart1;

static XScuGic xInterruptController;
static XScuGic *p_xInterruptController = &xInterruptController;

// Initialization
int Init_GIC(void);
int Init_SCUTimer(void);
int Init_Uart(void);

// Interrupt system
int addScuTimerToInterruptSystem(void);
int addUartToInterruptSystem(void);

// Interrupt handlers
void SCUTimer_ISR(void *CallBackRef);
void Uart_ISR(void *call_back_ref,u32 Event, unsigned int EventData);
//-----------------------------------------------------------------------
// void uart_control(struct ad9361_rf_phy *ad9361_phy, uint8_t *UartRecvIntrFlag, uint8_t *ReceiveBuffer, uint8_t *SendBuffer, XUartPs *p_Uart);
//----------------------------------------------------------------
uint32_t timer_counter = 0;
uint32_t uart_counter=0;
uint8_t TimerExpired = 0;

u8 UartRecvIntrFlag = 0;

u8 SendBuffer[LENGHT];
u8 ReceiveBuffer[LENGHT];

u8 ReceiveBufferPtr = 0;
//----------------------------------------------------------------

// user-defined static callback function
static int mycallback(unsigned char *  _header,
                      int              _header_valid,
                      unsigned char *  _payload,
                      unsigned int     _payload_len,
                      int              _payload_valid,
                      framesyncstats_s _stats,
                      void *           _userdata)
{
    printf("***** callback invoked!\n");

	printf("    header  (%s)\n",  _header_valid ? "valid" : "INVALID");
    printf("    payload (%s)\n", _payload_valid ? "valid" : "INVALID");
    framesyncstats_print(&_stats);

    // type-cast, de-reference, and increment frame counter
    unsigned int * counter = (unsigned int *) _userdata;
    (*counter)++;

    return 0;
}

static const float SCALE = 1.0f / 32767.0f;

void convert_rx_buffer(uint32_t *src, float complex *dst, size_t len) {
    for (size_t i = 0; i < len; i++) {
        int16_t i_val = (int16_t)(src[i] & 0xFFFF);
        int16_t q_val = (int16_t)((src[i] >> 16) & 0xFFFF);
        
        dst[i] = ((float)i_val * SCALE) + 
                 I * ((float)q_val * SCALE);
    }
}

// 
void axi_dmac_dev_to_mem_isr_wrapper(void *ctx, uint32_t event, void *extra)
{
    (void)event;
    (void)extra;
    // Вызываем оригинальную ISR
    axi_dmac_dev_to_mem_isr(ctx);
}

void axi_dmac_mem_to_dev_isr_wrapper(void *ctx, uint32_t event, void *extra)
{
    (void)event;
    (void)extra;
    axi_dmac_mem_to_dev_isr(ctx);
}

/***************************************************************************//**
 * @brief main
*******************************************************************************/
int main(void)
{
	// options
    unsigned int frame_counter   =   0;     // userdata passed to callback
    float        phase_offset    =   0.3f;  // carrier phase offset
    float        frequency_offset=   0.02f; // carrier frequency offset
    float        SNRdB           =  10.0f;  // signal-to-noise ratio [dB]
    float        noise_floor     = -40.0f;  // noise floor [dB]

	// allocate memory for arrays
    unsigned char header[8];                    // data header
    unsigned char payload[64];                  // data payload
    unsigned int  buf_len = LIQUID_FRAME64_LEN; // length of frame
    float complex buf[buf_len];                 // sample buffer

    // create frame generator
    framegen64 fg = framegen64_create();
    framegen64_print(fg);

	// create frame synchronizer using default properties
    framesync64 fs = framesync64_create(mycallback, (void*)&frame_counter);
    framesync64_print(fs);

    // initialize header, payload
    unsigned int i;
    for (i=0; i<8; i++)
        header[i] = i;
    for (i=0; i<64; i++)
        payload[i] = rand() & 0xff;

    // execute generator and assemble the frame
    framegen64_execute(fg, header, payload, buf);

    // print a few of the generated frame samples to the screen
    for (i=0; i<10; i++)
        printf("%3u : %12.8f + j*%12.8f\n", i, crealf(buf[i]), cimagf(buf[i]));

	// execute synchronizer and receive the entire frame at once
    framesync64_execute(fs, buf, buf_len);

	// 1. Находим максимальную амплитуду
    float max_amp = 0.0f;
    for (i = 0; i < buf_len; i++) {
        float amp = cabsf(buf[i]);
        if (amp > max_amp) max_amp = amp;
    }
    printf("Max amplitude: %.8f\n", max_amp);
    
    // 2. Вычисляем коэффициент нормализации
    float normalize_gain = 0.9f / max_amp;
    printf("Normalize gain: %.3f\n", normalize_gain);

	// Создаем массив для 16-битных данных (I и Q чередуются)
	uint32_t *dac_data_32bit = (uint32_t*)malloc(FRAME_LEN * 2 * sizeof(uint32_t));
	if (!dac_data_32bit) {
		printf("Error allocating dac_data_32bit\n");
		return -1;
	}

	#if 1
	// выделяем память для DMA (убедитесь, что это согласовано с кешем)
	uint32_t *frame_buffer = (uint32_t*)malloc(buf_len * sizeof(uint32_t));
	if (!frame_buffer) {
		// обработка ошибки
		printf("Error allocating frame_buffer\n");
		return -1;
	}

	// преобразуем данные
	for (i = 0; i < buf_len; i++) {

		// Масштабируем и квантуем
		// int16_t i_val = (int16_t)(crealf(buf[i]) * 32767.0f);
		// int16_t q_val = (int16_t)(cimagf(buf[i]) * 32767.0f);
		
		float i_norm = crealf(buf[i]) * normalize_gain;
        float q_norm = cimagf(buf[i]) * normalize_gain;

		int16_t i_val = (int16_t)(i_norm * 32767.0f);
        int16_t q_val = (int16_t)(q_norm * 32767.0f);

		// Проверка переполнения
		if (i_val > 32767 || i_val < -32768) {
			printf("WARNING: i_val overflow at %d: %d\n", i, i_val);
		}
		if (q_val > 32767 || q_val < -32768) {
			printf("WARNING: q_val overflow at %d: %d\n", i, q_val);
		}

		// Упаковываем в uint32_t
		frame_buffer[i] = ((uint32_t)(q_val & 0xFFFF) << 16) | (uint32_t)(i_val & 0xFFFF);
	}
	#if 0
	uint16_t val;
	// ...
	uint8_t byteLow = val & 0xff;       // берём маской младший байт, 0xff == 0b11111111
	uint8_t byteHigh = (val >> 8);      // младшие байты отсекутся при сдвиге
	#endif
	// print a few of the generated frame samples to the screen
    for (i=0; i<buf_len; i++){
		int16_t i_val = (int16_t)frame_buffer[i] & 0xffff;       // берём маской младший байт, 0xff == 0b11111111
		int16_t q_val = (int16_t)((frame_buffer[i] >> 16) & 0xFFFF);      // младшие байты отсекутся при сдвиге
        float i_float = (float)i_val / 32767.0f / normalize_gain;
        float q_float = (float)q_val / 32767.0f / normalize_gain;
		// printf("%3u : %6d + j*%6d (hex: 0x%04X + j*0x%04X)\n", i, i_val, q_val, (uint16_t)i_val, (uint16_t)q_val);

		// Восстанавливаем float для проверки
		// float i_float = (float)i_val / 32767.0f;
		// float q_float = (float)q_val / 32767.0f;
		
		printf("%3u : %6d + j*%6d  (float: %+8.6f + j*%+8.6f)\n", 
			i, i_val, q_val, i_float, q_float);
	}

	// Заполняем чередующимися I и Q
	for (i = 0; i < FRAME_LEN; i++) {
		// TX1: ваши данные
		dac_data_32bit[i] = frame_buffer[i];
		// TX2: нули
		// dac_data_32bit[i * 2 + 1] = 0;

	}

	float complex *rx_samples = (float complex*)malloc(1440 * sizeof(float complex));
	// convert_rx_buffer(frame_buffer, rx_samples, 1440);

	float inv_gain = 1.0f / normalize_gain;
    for (i = 0; i < buf_len; i++) {
        int16_t i_val = (int16_t)(frame_buffer[i] & 0xFFFF);
        int16_t q_val = (int16_t)((frame_buffer[i] >> 16) & 0xFFFF);
        
        rx_samples[i] = ((float)i_val / 32767.0f * inv_gain) + 
                        I * ((float)q_val / 32767.0f * inv_gain);
    }

	printf("\n=== Recovered samples ===\n");
	for (size_t i = 0; i < 10; i++) {
		printf("%3zu : %+12.8f + j*%+12.8f\n", 
			i, crealf(rx_samples[i]), cimagf(rx_samples[i]));
	}

	// execute synchronizer and receive the entire frame at once
    framesync64_execute(fs, rx_samples, buf_len);

	#endif
	int32_t status;
#ifdef XILINX_PLATFORM
	Xil_ICacheEnable();
	Xil_DCacheEnable();
	default_init_param.spi_param.extra = &xil_spi_param;
	default_init_param.spi_param.platform_ops = &xil_spi_ops;
#endif

	// NOTE: The user has to choose the GPIO numbers according to desired
	// carrier board.
	default_init_param.gpio_resetb.number = GPIO_RESET_PIN;

	default_init_param.gpio_sync.number = -1;
	default_init_param.gpio_cal_sw1.number = -1;
	default_init_param.gpio_cal_sw2.number = -1;

	if (AD9364_DEVICE)
		default_init_param.dev_sel = ID_AD9364;
	if (AD9363A_DEVICE)
		default_init_param.dev_sel = ID_AD9363A;

	ad9361_init(&ad9361_phy, &default_init_param);
	
	ad9361_set_tx_fir_config(ad9361_phy, tx_fir_config);
	ad9361_set_rx_fir_config(ad9361_phy, rx_fir_config);

	status = axi_dmac_init(&tx_dmac, &tx_dmac_init);
	if (status < 0) {
		printf("axi_dmac_init tx init error: %"PRIi32"\n", status);
		return status;
	}
	status = axi_dmac_init(&rx_dmac, &rx_dmac_init);
	if (status < 0) {
		printf("axi_dmac_init rx init error: %"PRIi32"\n", status);
		return status;
	}
	printf("tx_dmac address: 0x%08X\n", (uintptr_t)tx_dmac);
	printf("tx_dmac->base: 0x%08X\n", tx_dmac->base);


#ifndef AXI_ADC_NOT_PRESENT
#if defined XILINX_PLATFORM || defined LINUX_PLATFORM || defined ALTERA_PLATFORM
#ifdef DAC_DMA_EXAMPLE
	
	axi_dac_init(&ad9361_phy->tx_dac, &tx_dac_init);
	axi_adc_init(&ad9361_phy->rx_adc, &rx_adc_init);
	
	extern const uint32_t sine_lut_iq[1024];
	axi_dac_set_datasel(ad9361_phy->tx_dac, -1, AXI_DAC_DATA_SEL_DMA);
	printf("test1.\n");
	// axi_dac_load_custom_data(ad9361_phy->tx_dac, sine_lut_iq, NO_OS_ARRAY_SIZE(sine_lut_iq), (uintptr_t)dac_buffer);
	printf("=== frame_buffer content (before copy) ===\n");
	for (i = 0; i < 10; i++) {
		int16_t i_val = (int16_t)(frame_buffer[i] & 0xFFFF);
		int16_t q_val = (int16_t)((frame_buffer[i] >> 16) & 0xFFFF);
		printf("frame_buffer[%d]: I=%6d, Q=%6d\n", i, i_val, q_val);
	}
	// memcpy(dac_buffer, frame_buffer, FRAME_LEN * sizeof(uint32_t));
	axi_dac_load_custom_data(ad9361_phy->tx_dac, frame_buffer, FRAME_LEN, (uintptr_t)dac_buffer);
	// Теперь загружаем с правильным количеством (FRAME_LEN * 2)
	// axi_dac_load_custom_data(ad9361_phy->tx_dac, dac_data_32bit, FRAME_LEN * 2, (uintptr_t)dac_buffer);
	// memcpy(dac_buffer, frame_buffer, FRAME_LEN * sizeof(uint32_t));
	// Проверка, что данные не изменились после загрузки
	printf("=== After axi_dac_load_custom_data ===\n");
	for (i = 0; i < LIQUID_FRAME64_LEN*2; i++) {
		int16_t i_val = (int16_t)(dac_buffer[i] & 0xFFFF);
		int16_t q_val = (int16_t)((dac_buffer[i] >> 16) & 0xFFFF);
		printf("dac_buffer[%d]: I=%6d, Q=%6d\n", i, i_val, q_val);
	}
	printf("test2.\n");
#ifdef XILINX_PLATFORM
	Xil_DCacheFlush();
#endif
#else
	axi_dac_init(&ad9361_phy->tx_dac, &tx_dac_init);
	axi_dac_set_datasel(ad9361_phy->tx_dac, -1, AXI_DAC_DATA_SEL_DDS);
#endif
#endif
#endif
	
#ifndef AXI_ADC_NOT_PRESENT
#if (defined XILINX_PLATFORM || defined ALTERA_PLATFORM) && \
	(defined ADC_DMA_EXAMPLE)
	uint32_t samples = 16384;
	
#if (defined ADC_DMA_IRQ_EXAMPLE)

	printf("ADC_DMA_IRQ_EXAMPLE\n");

	/**
	 * Xilinx platform dependent initialization for IRQ.
	 */
	struct xil_irq_init_param xil_irq_init_par = {
		.type = IRQ_PS,
	};

	/**
	 * IRQ initial configuration.
	 */
	struct no_os_irq_init_param irq_init_param = {
		.irq_ctrl_id = INTC_DEVICE_ID,
		.platform_ops = &xil_irq_ops,
		.extra = &xil_irq_init_par,
	};

	/**
	 * IRQ instance.
	 */
	struct no_os_irq_ctrl_desc *irq_desc;

	status = no_os_irq_ctrl_init(&irq_desc, &irq_init_param);
	if(status < 0)
		return status;

	status = no_os_irq_global_enable(irq_desc);
	if (status < 0)
		return status;


	struct no_os_callback_desc rx_dmac_callback = {
		.ctx = rx_dmac,
		.legacy_callback = axi_dmac_dev_to_mem_isr_wrapper, // .legacy_callback // (void (*)(void *, uint32_t, void *)) // axi_dmac_default_isr
	};
	printf("4441\n");
	status = no_os_irq_register_callback(irq_desc,
					     XPAR_FABRIC_AXI_AD9361_ADC_DMA_IRQ_INTR, &rx_dmac_callback); //  AD9361_ADC_DMA_IRQ_INTR // XPAR_FABRIC_AXI_AD9361_ADC_DMA_IRQ_INTR
	if(status < 0)
		return status;
	printf("444\n");
	status = no_os_irq_trigger_level_set(irq_desc,
					     XPAR_FABRIC_AXI_AD9361_ADC_DMA_IRQ_INTR, NO_OS_IRQ_LEVEL_HIGH);
	if(status < 0)
		return status;

	status = no_os_irq_enable(irq_desc, XPAR_FABRIC_AXI_AD9361_ADC_DMA_IRQ_INTR);
	if(status < 0)
		return status;

	samples = 2097150;
#endif
	// NOTE: To prevent unwanted data loss, it's recommended to invalidate
	// cache after each axi_dmac_transfer_start() call, keeping in mind that the
	// size of the capture and the start address must be aligned to the size
	// of the cache line.

#ifdef DAC_DMA_EXAMPLE
#ifdef ADC_DMA_IRQ_EXAMPLE
	struct no_os_callback_desc tx_dmac_callback = {
		.ctx = tx_dmac,
		.legacy_callback = axi_dmac_mem_to_dev_isr_wrapper, // (void (*)(void *, uint32_t, void *)) // .legacy_callback // axi_dmac_default_isr // axi_dmac_mem_to_dev_isr_wrapper
	};

	status = no_os_irq_register_callback(irq_desc,
					     XPAR_FABRIC_AXI_AD9361_DAC_DMA_IRQ_INTR, &tx_dmac_callback);
	if(status < 0)
		return status;

	status = no_os_irq_enable(irq_desc, XPAR_FABRIC_AXI_AD9361_DAC_DMA_IRQ_INTR);
	if(status < 0)
		return status;
#endif
	
	struct axi_dma_transfer transfer = {
		// Number of bytes to write/read
		// .size = sizeof(sine_lut_iq),
		.size = FRAME_LEN * 2 * sizeof(uint32_t),
		// Transfer done flag
		.transfer_done = 0,
		// Signal transfer mode
		.cyclic = CYCLIC, // CYCLIC
		// Address of data source
		.src_addr = (uintptr_t)dac_buffer,
		// Address of data destination
		.dest_addr = 0
	};

	printf("=== TX Debug Info ===\n");
	printf("FRAME_LEN: %d\n", FRAME_LEN);
	printf("Expected size: %d bytes\n", FRAME_LEN * sizeof(uint32_t));
	printf("transfer.size: %d bytes\n", transfer.size);
	printf("dac_buffer address: 0x%08X\n", (uintptr_t)dac_buffer);
	printf("frame_buffer address: 0x%08X\n", (uintptr_t)frame_buffer);

	// Проверка первых 10 семплов в dac_buffer
	for (i = 0; i < 20; i++) {
		int16_t i_val = (int16_t)(dac_buffer[i] & 0xFFFF);
		int16_t q_val = (int16_t)((dac_buffer[i] >> 16) & 0xFFFF);
		printf("dac_buffer[%d]: I=%6d, Q=%6d\n", i, i_val, q_val);
	}
	printf("=====================\n");

	/* Transfer the data. */
	// axi_dmac_transfer_start(tx_dmac, &transfer);

	/* Flush cache data. */
	// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer,sizeof(sine_lut_iq));

	// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer, transfer.size);

	// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer, transfer.size);

	// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer, transfer.size);

	// no_os_mdelay(1000);

#endif

	struct axi_dma_transfer read_transfer = {
		// Number of bytes to write/read
		.size = sizeof(adc_buffer),
		// Transfer done flag
		.transfer_done = 0,
		// Signal transfer mode
		.cyclic = NO,
		// Address of data source
		.src_addr = 0,
		// Address of data destination
		.dest_addr = (uintptr_t)adc_buffer
	};

	/* Read the data from the ADC DMA. */
	// axi_dmac_transfer_start(rx_dmac, &read_transfer);

	/* Wait until transfer finishes */
	// status = axi_dmac_transfer_wait_completion(rx_dmac, 500);
	// if(status < 0)
	// 	return status;

#ifdef XILINX_PLATFORM

	// Xil_DCacheInvalidateRange((uintptr_t)adc_buffer, sizeof(adc_buffer));

	// printf("DAC_DMA_EXAMPLE: address=%#lx samples=%lu channels=%u bits=%lu\n",
	//        (uintptr_t)adc_buffer, NO_OS_ARRAY_SIZE(adc_buffer), rx_adc_init.num_channels,
	//        8 * sizeof(adc_buffer[0]));
#endif
#endif
#endif

#ifdef IIO_SUPPORT

	/**
	 * iio application configurations.
	 */
	//struct iio_init_param iio_init_par;

	/**
	 * iio axi adc configurations.
	 */
	struct iio_axi_adc_init_param iio_axi_adc_init_par;

	/**
	 * iio axi dac configurations.
	 */
	struct iio_axi_dac_init_param iio_axi_dac_init_par;

	/**
	 * iio ad9361 configurations.
	 */
	struct iio_ad9361_init_param iio_ad9361_init_param;

	/**
	 * iio instance descriptor.
	 */
	struct iio_axi_adc_desc *iio_axi_adc_desc;

	/**
	 * iio instance descriptor.
	 */
	struct iio_axi_dac_desc *iio_axi_dac_desc;

	/**
	 * iio ad9361 instance descriptor.
	 */
	struct iio_ad9361_desc *iio_ad9361_desc;

	/**
	 * iio devices corresponding to every device.
	 */
	struct iio_device *adc_dev_desc, *dac_dev_desc, *ad9361_dev_desc;

	status = axi_dmac_init(&tx_dmac, &tx_dmac_init);
	if(status < 0)
		return status;

	iio_axi_adc_init_par = (struct iio_axi_adc_init_param) {
		.rx_adc = ad9361_phy->rx_adc,
		.rx_dmac = rx_dmac,
#ifndef PLATFORM_MB
		.dcache_invalidate_range = (void (*)(uint32_t,
						     uint32_t))Xil_DCacheInvalidateRange
#endif
	};

	status = iio_axi_adc_init(&iio_axi_adc_desc, &iio_axi_adc_init_par);
	if(status < 0)
		return status;
	iio_axi_adc_get_dev_descriptor(iio_axi_adc_desc, &adc_dev_desc);
	struct iio_data_buffer read_buff = {
		.buff = (void *)ADC_DDR_BASEADDR,
		.size = 0xFFFFFFFF,
	};

	iio_axi_dac_init_par = (struct iio_axi_dac_init_param) {
		.tx_dac = ad9361_phy->tx_dac,
		.tx_dmac = tx_dmac,
#ifndef PLATFORM_MB
		.dcache_flush_range = (void (*)(uint32_t, uint32_t))Xil_DCacheFlushRange,
#endif
	};

	status = iio_axi_dac_init(&iio_axi_dac_desc, &iio_axi_dac_init_par);
	if (status < 0)
		return status;
	iio_axi_dac_get_dev_descriptor(iio_axi_dac_desc, &dac_dev_desc);

	struct iio_data_buffer write_buff = {
		.buff = (void *)DAC_DDR_BASEADDR,
		.size = 0xFFFFFFFF,
	};

	iio_ad9361_init_param = (struct iio_ad9361_init_param) {
		.ad9361_phy = ad9361_phy,
	};

	status = iio_ad9361_init(&iio_ad9361_desc, &iio_ad9361_init_param);
	if (status < 0)
		return status;
	iio_ad9361_get_dev_descriptor(iio_ad9361_desc, &ad9361_dev_desc);

	struct iio_app_device devices[] = {
		IIO_APP_DEVICE("cf-ad9361-lpc", iio_axi_adc_desc, adc_dev_desc, &read_buff, NULL),
		IIO_APP_DEVICE("cf-ad9361-dds-core-lpc", iio_axi_dac_desc, dac_dev_desc, NULL, &write_buff),
		IIO_APP_DEVICE("ad9361-phy", ad9361_phy, ad9361_dev_desc, NULL, NULL)
	};

	iio_app_run(devices, NO_OS_ARRAY_SIZE(devices));

#endif // IIO_SUPPORT

	printf("Done.\n");
//--------------------------------------------------------------------------------------------------
#if 0
status = ad9361_set_rx_sampling_freq(ad9361_phy, 3200000UL);
if(status != 0){
	printf("set_rx_sampling_freq: ERROR!\n");
}
#endif
//--------------------------------------------------------------------------------------------------
uint32_t sampling_freq_hz_rx=777;
ad9361_get_rx_sampling_freq(ad9361_phy, &sampling_freq_hz_rx);
printf("sampling_freq_hz_rx: %lu\n", sampling_freq_hz_rx);
//--------------------------------------------------------------------------------------------------
status = ad9361_set_rx_rf_bandwidth(ad9361_phy, 3200000UL);
if(status != 0){
	printf("set_rx_rf_bandwidth: ERROR!\n");
}
//--------------------------------------------------------------------------------------------------
uint32_t bandwidth_hz_rx=77;
ad9361_get_rx_rf_bandwidth(ad9361_phy, &bandwidth_hz_rx);
printf("bandwidth_hz_rx: %lu\n", bandwidth_hz_rx);
//--------------------------------------------------------------------------------------------------
#if 0
status = ad9361_set_tx_sampling_freq(ad9361_phy, 3.2E6); // 2.45E6
if(status != 0){
	printf("ad9361_set_tx_sampling_freq: ERROR!\n");
}
#endif
//--------------------------------------------------------------------------------------------------
#if 1
uint32_t sampling_freq_hz_tx=777;
ad9361_get_tx_sampling_freq(ad9361_phy, &sampling_freq_hz_tx);
printf("sampling_freq_hz_tx: %lu\n", sampling_freq_hz_tx);
#endif
//--------------------------------------------------------------------------------------------------
#if 1
status = ad9361_set_tx_rf_bandwidth(ad9361_phy, 3.2E+6); // 2.45E+6
if(status != 0){
	printf("ad9361_set_tx_rf_bandwidth: ERROR!\n");
}
#endif
//--------------------------------------------------------------------------------------------------
uint32_t bandwidth_hz_tx=777;
ad9361_get_tx_rf_bandwidth(ad9361_phy, &bandwidth_hz_tx);
printf("bandwidth_hz_tx: %lu\n", bandwidth_hz_tx);
//--------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------
#ifdef TDD_SWITCH_STATE_EXAMPLE
	uint32_t ensm_mode;
	struct no_os_gpio_init_param  gpio_init = {
		.platform_ops = GPIO_OPS,
		.extra = GPIO_PARAM
	};
	struct no_os_gpio_desc 	*gpio_enable_pin;
	struct no_os_gpio_desc 	*gpio_txnrx_pin;
	#if 1
	if (!ad9361_phy->pdata->fdd) {
		if (ad9361_phy->pdata->ensm_pin_ctrl) {
			
			printf("ad9361_phy->pdata->ensm_pin_ctrl\n");

			if (ad9361_phy->pdata->ensm_pin_pulse_mode) {
				printf("ad9361_phy->pdata->ensm_pin_pulse_mode\n");
			} else {
				printf("!ad9361_phy->pdata->ensm_pin_pulse_mode\n");
			}
		} else {
		#endif
			bool flagTx=true;
			bool flag=true;
			init_sec_stage();
			
			// uint16_t i = 1;
			while(1) {
				uart_control(ad9361_phy, &UartRecvIntrFlag, ReceiveBuffer, SendBuffer, 
					&uart1, &flagTx); //
			#if 0
				ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_RX);
				ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
				printf("SPI control - RX: %s\n",
				       ensm_mode == ENSM_MODE_RX ? "OK" : "Error");
				no_os_mdelay(1000);
			#endif

			if(flagTx){
				flagTx =false;
				if(flag){
					flag = false;
					ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
					if(ensm_mode != ENSM_MODE_ALERT){

						ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_ALERT);
						ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
						printf("SPI control - Alert: %s\n",
							ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
						no_os_mdelay(1000);
					}
					//--------------------------------------------------------------------------------------------------
				#if 1
					status = ad9361_set_tx_sampling_freq(ad9361_phy, 3.2E6); // 2.45E6
					if(status != 0){
						printf("ad9361_set_tx_sampling_freq: ERROR!\n");
					}
				#endif
					//--------------------------------------------------------------------------------------------------
				#if 1
					uint32_t sampling_freq_hz_tx=777;
					ad9361_get_tx_sampling_freq(ad9361_phy, &sampling_freq_hz_tx);
					printf("sampling_freq_hz_tx: %lu\n", sampling_freq_hz_tx);
				#endif
					//--------------------------------------------------------------------------------------------------
				}
			#if 1
				ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_TX);
				ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
				printf("SPI control - TX: %s\n",
						ensm_mode == ENSM_MODE_TX ? "OK" : "Error");
				no_os_mdelay(10);
			#endif	
				uint16_t count_tx = 100;
				while(count_tx--){ // count_tx--
					Xil_DCacheFlush();

					/* Transfer the data. */
					axi_dmac_transfer_start(tx_dmac, &transfer);

					/* Flush cache data. */
					// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer,sizeof(sine_lut_iq));
					Xil_DCacheInvalidateRange((uintptr_t)dac_buffer, transfer.size);

					// no_os_mdelay(10);

					if(count_tx==0){
						// Проверка первых 10 семплов в dac_buffer
						for (i = 0; i < 10; i++) {
							int16_t i_val = (int16_t)(dac_buffer[i] & 0xFFFF);
							int16_t q_val = (int16_t)((dac_buffer[i] >> 16) & 0xFFFF);
							printf("dac_buffer[%d]: I=%6d, Q=%6d\n", i, i_val, q_val);
						}
						printf("=====================\n");
					}
				}
			#if 1		
				ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_ALERT);
				ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
				printf("SPI control - Alert: %s\n",
						ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
				no_os_mdelay(1000);
				// flag =true;
			#endif
			}
		#if 0
			ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_TX);
			ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
			printf("SPI control - TX: %s\n",
					ensm_mode == ENSM_MODE_TX ? "OK" : "Error");
			no_os_mdelay(10000);
		#endif
		#if 0		
			ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_ALERT);
			ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
			printf("SPI control - Alert: %s\n",
					ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
			no_os_mdelay(1000);
		#endif
			}
		}
	}
#endif

	// Освобождение памяти
	free(frame_buffer);
	free(rx_samples);
	free(dac_data_32bit);

	// destroy objects
    framegen64_destroy(fg);
    framesync64_destroy(fs);

	printf("done.\n");

	ad9361_remove(ad9361_phy);

#ifdef XILINX_PLATFORM
	Xil_DCacheDisable();
	Xil_ICacheDisable();
#endif

	return 0;
}

void init_sec_stage(){
	/* Initialize SCUGIC */
	if( Init_GIC() == XST_SUCCESS)
	{
		xil_printf("\nSCUGIC initialized \r\n");
	}

	/* Initialize SCU Timer */
#if 1
	if (Init_SCUTimer() == XST_SUCCESS)
	{
		xil_printf("SCU Timer initialized \r\n");
	}
#endif

	/* Initialize UART0 */
	if(Init_Uart() == XST_SUCCESS)
	{
		xil_printf("Uart initialized \r\n");
	}

	/* Add SCU Timer to interrupt system */
#if 1
	if (addScuTimerToInterruptSystem() == XST_SUCCESS)
	{
		xil_printf("SCU Timer added to interrupt system \r\n");
	}
#endif

	/* Add UART0 to interrupt system */
	if (addUartToInterruptSystem() == XST_SUCCESS)
	{
		xil_printf("Uart added to interrupt system \r\n");
	}

	/* Enable interrupts */
	xil_printf("Enabling interrupts \r\n");
	Xil_ExceptionEnable();
#if 1
	/* Start SCU timer */
	xil_printf("Starting the SCU Timer \r\n");
	XScuTimer_Start(p_XScuTimer);
#endif
	xil_printf("Entering main loop \r\n");
}

void SCUTimer_ISR(void *CallBackRef)
{
	XScuTimer *TimerInstancePtr = (XScuTimer *) CallBackRef;

	if (XScuTimer_IsExpired(p_XScuTimer))
	{
		XScuTimer_ClearInterruptStatus(TimerInstancePtr);
		TimerExpired++;
		if (TimerExpired == 1)
		{
			timer_counter++;
			TimerExpired=0;
			XScuTimer_EnableInterrupt(TimerInstancePtr);
		}
	}

}


void Uart_ISR(void *call_back_ref,u32 Event, unsigned int EventData)
{
#if 0
	uint8_t cBuffer;
	uint8_t flag = 0;
	uint8_t count;
	UartRecvIntrFlag = 1;
	if (Event == XUARTPS_EVENT_RECV_DATA)
	{
		count = EventData;
		XUartPs_Recv(p_Uart, &cBuffer, 1); //read the data  available in UART receive buffer
		flag = 1; //Set up the flag
	}
#endif

	if (Event == XUARTPS_EVENT_RECV_DATA)
	{
		if(ReceiveBuffer[ReceiveBufferPtr] == '\0')
		{
			ReceiveBufferPtr = 0;
			UartRecvIntrFlag = 1;
		}
		else if(++ReceiveBufferPtr == 32)
		{
			ReceiveBufferPtr = 0;
		}
	}

	//XUartLite_Recv(&Uart, (ReceiveBuffer ReceiveBufferPtr), 1);
	XUartPs_Recv(p_Uart, (ReceiveBuffer+ReceiveBufferPtr), 1); //read the data  available in UART receive buffer
}

int Init_GIC(void)
{
	XScuGic_Config *p_GICConfig = NULL;

	int status;
	p_GICConfig = XScuGic_LookupConfig(XPAR_PS7_SCUGIC_0_DEVICE_ID);
	if (p_GICConfig == NULL)
	{
		status = XST_FAILURE;
		return status;
	}

	status = XScuGic_CfgInitialize(p_xInterruptController, p_GICConfig, p_GICConfig->CpuBaseAddress);

	status = XScuGic_SelfTest(p_xInterruptController);
	if (status != XST_SUCCESS)
	{
		xil_printf("GIC config init failed \r\n");
		return XST_FAILURE;
	}

 	Xil_ExceptionInit();

 	Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_IRQ_INT,(Xil_ExceptionHandler)XScuGic_InterruptHandler,p_xInterruptController);
	return XST_SUCCESS;
}

int Init_SCUTimer(void)
{
	XScuTimer_Config *p_SCUTimerConfig = NULL;

	int status;
	p_SCUTimerConfig = XScuTimer_LookupConfig(XPAR_PS7_SCUTIMER_0_DEVICE_ID);
 	if (p_SCUTimerConfig == NULL)
	{
 		status = XST_FAILURE;
 		return status;
	}
	status = XScuTimer_CfgInitialize(p_XScuTimer, p_SCUTimerConfig, p_SCUTimerConfig->BaseAddr);
	if (status != XST_SUCCESS){
		xil_printf("SCU Timer cfg init failed \r\n");
		return status;
	}
	status = XScuTimer_SelfTest(p_XScuTimer);
	if (status != XST_SUCCESS){
		xil_printf("SCU Timer cfg init failed \r\n");
		return status;
	}
	XScuTimer_EnableInterrupt(p_XScuTimer);
 	XScuTimer_EnableAutoReload(p_XScuTimer);
	XScuTimer_LoadTimer(p_XScuTimer, SCU_TIMER_VALUE);

	return XST_SUCCESS;

}

int Init_Uart(void)
{
	XUartPs_Config *p_UartConfig = NULL;

	int status;
	u32 IntrMask;

	p_UartConfig = XUartPs_LookupConfig(XPAR_PS7_UART_1_DEVICE_ID);

	if (p_UartConfig == NULL)
	{
		status = XST_FAILURE;
		return status;
	}
	status = XUartPs_CfgInitialize(p_Uart, p_UartConfig, p_UartConfig->BaseAddress);
	if (status != XST_SUCCESS)
	{
		xil_printf("Uart config init failed \r\n");
		return XST_FAILURE;
	}
	status = XUartPs_SelfTest(p_Uart);
	if (status != XST_SUCCESS)
	{
		return status;
	}

	IntrMask = XUARTPS_IXR_RXOVR | XUARTPS_IXR_RXFULL | XUARTPS_IXR_OVER;

	if (p_Uart->Platform == XPLAT_ZYNQ_ULTRA_MP)
	{
		IntrMask |= XUARTPS_IXR_RBRK;
	}

	XUartPs_SetInterruptMask(p_Uart, IntrMask);

	// Set FIFO threshold.
	XUartPs_SetFifoThreshold(p_Uart, 1);

	/* Set the UART in Normal Mode */
	XUartPs_SetOperMode(p_Uart, XUARTPS_OPER_MODE_NORMAL);

	return XST_SUCCESS;

}

int addScuTimerToInterruptSystem(void)
{
	int status;
	status = XScuGic_Connect(p_xInterruptController,XPAR_PS7_SCUTIMER_0_INTR,(Xil_ExceptionHandler) SCUTimer_ISR,(void *) p_XScuTimer);
	if (status != XST_SUCCESS)
	{
		return XST_FAILURE;
	}
	XScuGic_SetPriorityTriggerType(p_xInterruptController,XPAR_PS7_SCUTIMER_0_INTR,SCU_TIMER_INTR_PRI,SCU_TIMER_INTR_TRIG);
	XScuGic_Enable(p_xInterruptController, XPAR_PS7_SCUTIMER_0_INTR);
	return status;
}

int addUartToInterruptSystem(void)
{
	int status;

		status = XScuGic_Connect(p_xInterruptController,XPAR_PS7_UART_1_INTR,(Xil_ExceptionHandler)XUartPs_InterruptHandler ,(void *) p_Uart); //
		if (status != XST_SUCCESS)
		{
			return XST_FAILURE;
		}
		XScuGic_SetPriorityTriggerType(p_xInterruptController,XPAR_PS7_UART_1_INTR,UART_INTR_PRI,UART_INTR_TRIG);
		XUartPs_SetHandler(p_Uart, (XUartPs_Handler)Uart_ISR, p_xInterruptController);
		XScuGic_Enable(p_xInterruptController, XPAR_PS7_UART_1_INTR);
		return status;
}