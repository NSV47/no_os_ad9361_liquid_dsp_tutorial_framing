#include "control_uart.h"

void uart_control(struct ad9361_rf_phy *ad9361_phy, uint8_t *UartRecvIntrFlag, 
	uint8_t *ReceiveBuffer, uint8_t *SendBuffer, XUartPs *p_Uart, bool *flagTx){
	//------------------------

	int32_t status;
	uint8_t sendStrLen = 0; // u8
	//------------------------
	if(*UartRecvIntrFlag)
	{
		(*UartRecvIntrFlag) = 0;
		if(strcmp("LED On", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "LED is On\r");
			//XGpio_DiscreteSet(&Gpio, XGPIO_IR_CH1_MASK, LED2);
		}
		else if(strcmp("send frame", (char*)ReceiveBuffer) == 0)
		{
			// strcpy((char*)SendBuffer, "LED is Off\r");
			strcpy((char*)SendBuffer, "send frame\r\n");
			//XGpio_DiscreteClear(&Gpio, XGPIO_IR_CH1_MASK, LED2);
			*flagTx=true;
		}
		else if(strcmp("LED Off", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "LED is Off\r");
			//XGpio_DiscreteClear(&Gpio, XGPIO_IR_CH1_MASK, LED2);
		}
		else if(strcmp("help", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "help\r");
			print("LED On\r\n");
			print("LED Off\r\n");
			printf("-------Device Global Settings---------\n");
			print("set ensm X (0: TX | 1: RX | 2: ALERT)\r\n");
			print("get ensm\r\n");
			printf("-------Receive Chain Settings---------\n");
			print("set gain XXX (* 1300 � 4000 MHz|   -3 dB | 71 dB)\r\n");
			print("get gain\r\n");
			print("set band XXX\r\n");
			print("get band\r\n");
			print("set samp XXX\r\n");
			print("get samp\r\n");
			print("set rxlo XXX\r\n");
			print("get rxlo\r\n");
			print("get rssi\r\n");
			print("set gcmo X (Manual gain (0); Fast attack AGC (1); Slow attack AGC (2); Hybrid AGC (3). See register 0x0FA, bits [D4], [D1:D0].)\r\n");
			print("get gcmo\r\n");
			print("set rxfi X\r\n");
			print("get rxfi\r\n");
			print("set rftr X\r\n");
			print("get rftr\r\n");
			print("set bbtr X\r\n");
			print("get bbtr\r\n");
			print("set qutr X\r\n");
			print("get qutr\r\n");
			print("set rxin X\r\n");
			print("get rxin\r\n");
			print("get rxlp\r\n");
			printf("-------Transmit Chain Settings---------\n");
			print("get txat\r\n");
			print("get txba\r\n");
			print("get txsa\r\n");
			print("get txlf\r\n");
			print("get txfi\r\n");
			print("get txrs\r\n");
			print("get txou\r\n");
			print("get txac\r\n");
			print("get txlp\r\n");
			printf("-------Other Info---------\n");
			print("get trxp\r\n");
			print("get trxr\r\n");
			print("get temp\r\n");
			print("set bist XXXX\r\n");
			print("get bist\r\n");
		}
		else if(strncmp("set value", (char*)ReceiveBuffer, 9) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "set value\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+10);
			printf("value: %d\r\n", value);
		}
//-----------------Device Global Settings-------------------------------------------------
		else if(strncmp("set ensm", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "set ensm\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if (!ad9361_phy->pdata->fdd) {
				if(value>=0&&value<8){
					//status = ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_RX);
					status = ad9361_set_en_state_machine_mode(ad9361_phy, value);
					if(status<0){
						printf("ad9361_set_en_state_machine_mode: ERROR\r\n");
					}
				}else{
					printf("value is not is the range!\n");
				}
			}else{
				printf("!ad9361_phy->pdata->fdd: FALSE\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get ensm", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get ensm\r");
			uint32_t ensm_mode;
			ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
			printf("SPI control - RX: %s\n", ensm_mode == ENSM_MODE_RX ? "OK" : "Error");
			printf("SPI control - ALERT: %s\n", ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
		}
//-----------------Receive Chain Settings--------------------------------------------------
		else if(strncmp("set gain", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			/*
			 * RX LO Range     Min GAIN  Max Gain
			 * --------------- --------- ----------
			 *  70 � 1300 MHz |   -1 dB | 73 dB
			 * --------------- --------- ----------
			 * 1300 � 4000 MHz|   -3 dB | 71 dB
			 * --------------- --------- ----------
			 * 4000 � 6000 MHz|  -10 dB | 62 dB
			 */
			strcpy((char*)SendBuffer, "set gain\r");
			int32_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			uint64_t lo_freq_hz_rx=777;
			ad9361_get_rx_lo_freq(ad9361_phy, &lo_freq_hz_rx);
			uint8_t gc_mode_0=77;
			uint8_t gc_mode_1=77;
			ad9361_get_rx_gain_control_mode(ad9361_phy, 0, &gc_mode_0);
			ad9361_get_rx_gain_control_mode(ad9361_phy, 1, &gc_mode_1);
			if(gc_mode_0==0){                                                 // manual mode
				if(lo_freq_hz_rx>=1300000000&&lo_freq_hz_rx<=4000000000){
					if(value>=-3&&value<=71){
						status = ad9361_set_rx_rf_gain(ad9361_phy, 0, value);
						if(status != 0){
							printf("ad9361_set_rx_rf_gain: ERROR!\n");
						}
					}else{
						printf("value is not is the range!\n");
					}
				}else{
					printf("There is a different gain range for these frequencies");
				}
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get gain", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get gain\r");
			int32_t gain_db_0=77;
			int32_t gain_db_1=77;
			ad9361_get_rx_rf_gain(ad9361_phy, 0, &gain_db_0);
			ad9361_get_rx_rf_gain(ad9361_phy, 1, &gain_db_1);
			printf("gain_db_0: %lu\n", gain_db_0);
			printf("gain_db_1: %lu\n", gain_db_1);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set band", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "set band\r");
			uint32_t value;
			value = atol(ReceiveBuffer+9);
			if(value>=200000&&value<=56000000){
				status = ad9361_set_rx_rf_bandwidth(ad9361_phy, value);
				if(status != 0){
					printf("set_rx_rf_bandwidth: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
			printf("value: %ld\r\n", value);
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get band", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get band\r");
			uint32_t bandwidth_hz_rx=77;
			ad9361_get_rx_rf_bandwidth(ad9361_phy, &bandwidth_hz_rx);
			printf("bandwidth_hz_rx: %lu\n", bandwidth_hz_rx);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set samp", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "set samp\r");
			uint32_t value;
			value = atol(ReceiveBuffer+9);
			printf("value: %ld\r\n", value);
//				if(value>=3000000&&value<=30720000){                                                   // disabled protection on request E. 140224
				status = ad9361_set_rx_sampling_freq(ad9361_phy, value);
				if(status != 0){
					printf("set_rx_sampling_freq: ERROR!\n");
				}
//				}else{
//					printf("value is not is the range!\n");
//				}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get samp", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get samp\r");
			uint32_t sampling_freq_hz_rx=777;
			ad9361_get_rx_sampling_freq(ad9361_phy, &sampling_freq_hz_rx);
			printf("sampling_freq_hz_rx: %lu\n", sampling_freq_hz_rx);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set rxlo", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "set rxlo\r");
			uint64_t value;
			value = atoll(ReceiveBuffer+9);
			printf("value: %lld\r\n", value);
			if(value>=70000000&&value<=6000000000){
				status = ad9361_set_rx_lo_freq(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_lo_freq: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rxlo", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get rxlo\r");
			uint64_t lo_freq_hz_rx=777;
			ad9361_get_rx_lo_freq(ad9361_phy, &lo_freq_hz_rx);
			printf("lo_freq_hz: %llu\n", lo_freq_hz_rx);
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rssi", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "get rssi\r");
			struct rf_rssi ch0;
			struct rf_rssi ch1;

			ad9361_get_rx_rssi(ad9361_phy, 0, &ch0);
			ad9361_get_rx_rssi(ad9361_phy, 1, &ch1);
			printf("ch0: %lu %lu %lu %ld %d\n", ch0.ant, ch0.symbol, ch0.preamble, ch0.multiplier, ch0.duration);
			printf("ch1: %lu %lu %lu %ld %d\n", ch1.ant, ch1.symbol, ch1.preamble, ch1.multiplier, ch1.duration);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set gcmo", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set gcmo\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value>=0&&value<=3){
				status = ad9361_set_rx_gain_control_mode(ad9361_phy, 0, value);
				if(status != 0){
					printf("ad9361_set_rx_gain_control_mode: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get gcmo", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get gcmo\r");
			uint8_t gc_mode_0=77;
			uint8_t gc_mode_1=77;
			ad9361_get_rx_gain_control_mode(ad9361_phy, 0, &gc_mode_0);
			ad9361_get_rx_gain_control_mode(ad9361_phy, 1, &gc_mode_1);
			printf("gc_mode_0: %d\n", gc_mode_0);
			printf("gc_mode_1: %d\n", gc_mode_1);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set rxfi", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set rxfi\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value==0||value==1){
				status = ad9361_set_rx_fir_en_dis(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_fir_en_dis: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}

		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rxfi", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get rxfi\r");
			uint8_t rx_fir=77;
			ad9361_get_rx_fir_en_dis(ad9361_phy, &rx_fir);
			printf("rx_fir: %d\n", rx_fir);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set rftr", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set rftr\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value==0||value==1){
				status = ad9361_set_rx_rfdc_track_en_dis(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_rfdc_track_en_dis: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rftr", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get rftr\r");
			uint8_t rx_rfdc_track = 77;
			ad9361_get_rx_rfdc_track_en_dis(ad9361_phy, &rx_rfdc_track);
			printf("rx_rfdc_track: %d\n", rx_rfdc_track);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set bbtr", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set bbtr\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value==0||value==1){
				status = ad9361_set_rx_bbdc_track_en_dis(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_bbdc_track_en_dis: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get bbtr", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get bbtr\r");
			uint8_t rx_bbdc_track = 77;
			ad9361_get_rx_bbdc_track_en_dis(ad9361_phy, &rx_bbdc_track);
			printf("rx_bbdc_track: %d\n", rx_bbdc_track);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set qutr", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set qutr\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value==0||value==1){
				status = ad9361_set_rx_quad_track_en_dis(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_quad_track_en_dis: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get qutr", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get qutr\r");
			uint8_t rx_quad_track = 77;
			ad9361_get_rx_quad_track_en_dis(ad9361_phy, &rx_quad_track);
			printf("rx_quad_track: %d\n", rx_quad_track);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set rxin", (char*)ReceiveBuffer, 8) == 0)
		{
			strcpy((char*)SendBuffer, "set rxin\r");
			uint8_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);
			if(value>=0&&value<9){
				status = ad9361_set_rx_rf_port_input(ad9361_phy, value);
				if(status != 0){
					printf("ad9361_set_rx_rf_port_input: ERROR!\n");
				}
			}else{
				printf("value is not is the range!\n");
			}
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rxin", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get rxin\r");
			uint32_t rx_rf_port_input = 777;
			ad9361_get_rx_rf_port_input (ad9361_phy, &rx_rf_port_input);
			printf("rx_rf_port_input: %ld\n", rx_rf_port_input);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_rx_fastlock_store(struct ad9361_rf_phy *phy, uint32_t profile)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_rx_fastlock_recall(struct ad9361_rf_phy *phy, uint32_t profile)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_rx_fastlock_load(struct ad9361_rf_phy *phy, uint32_t profile, uint8_t *values)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_rx_fastlock_save(struct ad9361_rf_phy *phy, uint32_t profile, uint8_t *values)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_rx_lo_powerdown(struct ad9361_rf_phy *phy, uint8_t option)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get rxlp", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get rxlp\r");
			uint8_t rx_lo_power=77;
			ad9361_get_rx_lo_power(ad9361_phy, &rx_lo_power);
			printf("rx_lo_power: %d\n", rx_lo_power);
		}
//-----------------------------Transmit Chain Settings-------------------------------------
		/*
		 * int32_t ad9361_set_tx_attenuation(struct ad9361_rf_phy *phy, uint8_t ch, uint32_t attenuation_mdb)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txat", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txat\r");
			uint32_t attenuation_mdb_0=777;
			uint32_t attenuation_mdb_1=777;
			ad9361_get_tx_attenuation(ad9361_phy, 0, &attenuation_mdb_0);
			ad9361_get_tx_attenuation(ad9361_phy, 1, &attenuation_mdb_1);
			printf("attenuation_mdb_0: %lu\n", attenuation_mdb_0);
			printf("attenuation_mdb_1: %lu\n", attenuation_mdb_1);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_rf_bandwidth(struct ad9361_rf_phy *phy, uint32_t  bandwidth_hz)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txba", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txba\r");
			uint32_t bandwidth_hz_tx=777;
			ad9361_get_tx_rf_bandwidth(ad9361_phy, &bandwidth_hz_tx);
			printf("bandwidth_hz_tx: %lu\n", bandwidth_hz_tx);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_sampling_freq(struct ad9361_rf_phy *phy, uint32_t sampling_freq_hz)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txsa", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txsa\r");
			uint32_t sampling_freq_hz_tx=777;
			ad9361_get_tx_sampling_freq(ad9361_phy, &sampling_freq_hz_tx);
			printf("sampling_freq_hz_tx: %lu\n", sampling_freq_hz_tx);
		}

//-----------------------------------------------------------------------------------------
		else if(strcmp("get txlf", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txlf\r");
			uint64_t lo_freq_hz_tx=777;
			ad9361_get_tx_lo_freq(ad9361_phy, &lo_freq_hz_tx);
			printf("lo_freq_hz: %llu\n", lo_freq_hz_tx);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_lo_freq(struct ad9361_rf_phy *phy, uint64_t lo_freq_hz)
		 */
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_lo_int_ext(struct ad9361_rf_phy *phy, uint8_t int_ext)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_fir_config(struct ad9361_rf_phy *phy, AD9361_TXFIRConfig fir_cfg)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_get_tx_fir_config(struct ad9361_rf_phy *phy, uint8_t tx_ch, AD9361_TXFIRConfig *fir_cfg)
		 */
//------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_fir_en_dis(struct ad9361_rf_phy *phy, uint8_t en_dis)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txfi", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txfi\r");
			uint8_t tx_fir=77;
			ad9361_get_tx_fir_en_dis(ad9361_phy, &tx_fir);
			printf("tx_fir: %d\n", tx_fir);
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txrs", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txrs\r");
			uint32_t rssi_db_tx_1000_ch0=777;
			uint32_t rssi_db_tx_1000_ch1=777;
			ad9361_get_tx_rssi(ad9361_phy, 0, &rssi_db_tx_1000_ch0);
			ad9361_get_tx_rssi(ad9361_phy, 1, &rssi_db_tx_1000_ch1);
			printf("rssi_db_tx_1000_ch0: %lu\n", rssi_db_tx_1000_ch0);
			printf("rssi_db_tx_1000_ch1: %lu\n", rssi_db_tx_1000_ch1);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_rf_port_output (struct ad9361_rf_phy *phy, uint32_t mode)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txou", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txou\r");
			uint32_t tx_rf_port_output=777;
			ad9361_get_tx_rf_port_output (ad9361_phy, &tx_rf_port_output);
			printf("tx_rf_port_output: %lu\n", tx_rf_port_output);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_tx_auto_cal_en_dis (struct ad9361_rf_phy *phy, uint8_t en_dis)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txac", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txac\r");
			uint8_t tx_auto_cal=77;
			ad9361_get_tx_auto_cal_en_dis(ad9361_phy, &tx_auto_cal);
			printf("tx_auto_cal: %d\n", tx_auto_cal);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_tx_fastlock_store(struct ad9361_rf_phy *phy, uint32_t profile)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_tx_fastlock_recall(struct ad9361_rf_phy *phy, uint32_t profile)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_tx_fastlock_load(struct ad9361_rf_phy *phy, uint32_t profile, uint8_t *values)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_tx_fastlock_save(struct ad9361_rf_phy *phy, uint32_t profile, uint8_t *values)
		 */
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_tx_lo_powerdown(struct ad9361_rf_phy *phy, uint8_t option)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get txlp", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get txlp\r");
			uint8_t tx_lo_power=77;
			ad9361_get_tx_lo_power(ad9361_phy, &tx_lo_power);
			printf("tx_lo_power: %d\n", tx_lo_power);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_trx_path_clks(struct ad9361_rf_phy *phy, uint32_t *rx_path_clks,uint32_t *tx_path_clks)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get trxp", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get trxp\r");
			uint32_t rx_path_clks[] = {0, 0, 0, 0, 0, 0};
			uint32_t tx_path_clks[] = {0, 0, 0, 0, 0, 0};
			ad9361_get_trx_path_clks(ad9361_phy, rx_path_clks, tx_path_clks);
			printf("rx_path_clks: %ld %ld %ld %ld %ld %ld\n", rx_path_clks[0], rx_path_clks[1], rx_path_clks[2], rx_path_clks[3], rx_path_clks[4], rx_path_clks[5]);
			printf("tx_path_clks: %ld %ld %ld %ld %ld %ld\n", tx_path_clks[0], tx_path_clks[1], tx_path_clks[2], tx_path_clks[3], tx_path_clks[4], tx_path_clks[5]);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_no_ch_mode(struct ad9361_rf_phy *phy, uint8_t no_ch_mode)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_do_mcs(struct ad9361_rf_phy *phy_master, struct ad9361_rf_phy *phy_slave)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_trx_fir_en_dis (struct ad9361_rf_phy *phy, uint8_t en_dis)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_set_trx_rate_gov (struct ad9361_rf_phy *phy, uint32_t rate_gov)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get trxr", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get trxr\r");
			uint32_t get_trx_rate_gov = 77;
			ad9361_get_trx_rate_gov(ad9361_phy, &get_trx_rate_gov);
			printf("get_trx_rate_gov: %ld\n", get_trx_rate_gov);
		}
//-----------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_do_calib(struct ad9361_rf_phy *phy, uint32_t cal, int32_t arg)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_trx_load_enable_fir(struct ad9361_rf_phy *phy, AD9361_RXFIRConfig rx_fir_cfg, AD9361_TXFIRConfig tx_fir_cfg)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_do_dcxo_tune_coarse(struct ad9361_rf_phy *phy, uint32_t coarse)
		 */
//----------------------------------------------------------------------------------------------------------
		/*
		 * int32_t ad9361_do_dcxo_tune_fine(struct ad9361_rf_phy *phy, uint32_t fine)
		 */
//-----------------------------------------------------------------------------------------
		else if(strcmp("get temp", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			strcpy((char*)SendBuffer, "get temp\r");
			int32_t temp1;
			ad9361_get_temperature(ad9361_phy, &temp1);
			printf("temperature: %ld\n", temp1);
		}
//-----------------------------------------------------------------------------------------
		else if(strncmp("set bist", (char*)ReceiveBuffer, 8) == 0) // ������� � ����
		{
			/*
			 *  int32_t ad9361_bist_tone(struct ad9361_rf_phy *phy, enum ad9361_bist_mode mode, uint32_t freq_Hz, uint32_t level_dB, uint32_t mask)
			 */

			/*
			 *  bist_tone <Injection Point> <Tone Frequency> <Tone Level> <Channel Mask>
			 */

			/*
			 *  else if(strncmp("set rxin", (char*)ReceiveBuffer, 8) == 0){
			 *		strcpy((char*)SendBuffer, "set rxin\r");
			 *		uint8_t value;
			 *		value = atoi(ReceiveBuffer+9);
			 *		printf("value: %d\r\n", value);
			 */

			/*
			 *  enum ad9361_bist_mode {
			 *		BIST_DISABLE,
			 *		BIST_INJ_TX,
			 * 		BIST_INJ_RX,
			 *	};
			 */
			strcpy((char*)SendBuffer, "set bist\r");

			uint16_t value;
			value = atoi(ReceiveBuffer+9);
			printf("value: %d\r\n", value);

			enum ad9361_bist_mode mode;
			uint32_t freq_Hz;
			uint32_t level_dB;
			uint32_t mask;

			mask = value % 10;
			value /= 10;
			level_dB = value % 10;
			value /= 10;
			freq_Hz = value % 10;
			value /= 10;
			mode = value % 10;

			switch(mode)
			{
				case 0:
					mode=BIST_DISABLE;
					break;
				case 1:
					mode=BIST_INJ_TX;
					break;
				case 2:
					mode=BIST_INJ_RX;
					break;
			}

			if(mode>=0&&mode<=2){                                                                                // the Injection Point is not within the acceptable range
				if(freq_Hz<=3){                                                                                  // Desired Tone Frquency in Hz (driver will internally choose the closest match\r\n
					if(level_dB==0||level_dB==6||level_dB==12||level_dB==18){                                    // the Tone Level (dbFS) is not within the acceptable range
						if(mask>=0&&mask<=3){                                                                    // the Channel Mask is not within the acceptable range
							status = ad9361_bist_tone(ad9361_phy, mode, freq_Hz, level_dB, mask);
							if(status != 0){
								printf("ad9361_bist_tone: ERROR!\n");
							}
						}else{
							printf("the Channel Mask is not within the acceptable range\r\n");
						}
					}else{
						printf("the Tone Level (dbFS) is not within the acceptable range\r\n");
					}
				}else{
					printf("Desired Tone Frquency in Hz (driver will internally choose the closest match\r\n");
				}
			}else{
				printf("the Injection Point is not within the acceptable range\r\n");
			}

			//ad9361_get_bist_tone(ad9361_phy, &mode, &freq_Hz, &level_dB, &mask);
			printf("set_bist_tone: %d %ld %ld %ld\n", mode, freq_Hz, level_dB, mask);
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("get bist", (char*)ReceiveBuffer) == 0) // ������� � ����
		{
			/*
			 *  void ad9361_get_bist_tone(struct ad9361_rf_phy *phy, enum ad9361_bist_mode *mode, uint32_t *freq_Hz, uint32_t *level_dB, uint32_t *mask)
			 */
			strcpy((char*)SendBuffer, "get bist\r");

			enum ad9361_bist_mode mode;
			uint32_t freq_Hz;
			uint32_t level_dB;
			uint32_t mask;
			ad9361_get_bist_tone(ad9361_phy, &mode, &freq_Hz, &level_dB, &mask);
			printf("get_bist_tone: %d %ld %ld %ld\n", mode, freq_Hz, level_dB, mask);
		}
//-----------------------------------------------------------------------------------------
		else if(strcmp("LED Offf", (char*)ReceiveBuffer) == 0)
		{
			strcpy((char*)SendBuffer, "LED is Off\r");
			//XGpio_DiscreteClear(&Gpio, XGPIO_IR_CH1_MASK, LED2);
		}
		else
		{
			strcpy((char*)SendBuffer, "Unknown command: ");
			strcat((char*)SendBuffer, (char*)ReceiveBuffer);
			strcat((char*)SendBuffer, "\r");
		}

		sendStrLen = strlen((char*)SendBuffer);

		XUartPs_Send(p_Uart, SendBuffer, sendStrLen);
	}
}
