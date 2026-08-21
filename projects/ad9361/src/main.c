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

/******************************************************************************/
/***************************** Include Files **********************************/
/******************************************************************************/

#include "main.h"

struct axi_dmac *rx_dmac;

struct axi_dmac *tx_dmac;

struct ad9361_rf_phy *ad9361_phy;
#ifdef FMCOMMS5
struct ad9361_rf_phy *ad9361_phy_b;
#endif

#define MY_ADDRESS 0x02

bool flagRepeater = false;
int start=3, finish=5; // начальная и конечная вершины
// Глобальная переменная
// message_t *received_msg = NULL;

// Структура полезной нагрузки
typedef struct {
    uint8_t src_addr;      // Адрес источника (1 байт)
	uint8_t rpt_addr;      // Адрес ретранслятора (1 байт)
	uint8_t dst_addr;      // Адрес получателя (1 байт)
    uint8_t msg_type;      // Тип сообщения (1 байт)
    uint8_t msg_len;       // Длина данных (1 байт)
    uint8_t data[59];      // Сами данные (до 60 байт)
} __attribute__((packed)) message_t;

// user-defined static callback function
static int mycallback(unsigned char *  _header,
                      int              _header_valid,
                      unsigned char *  _payload,
                      unsigned int     _payload_len,
                      int              _payload_valid,
                      framesyncstats_s _stats,
                      void *           _userdata)
{
    if(_header_valid){
		printf("***** callback invoked!\n");
		printf("    header  (%s)\n",  _header_valid ? "valid" : "INVALID");
		printf("    payload (%s)\n", _payload_valid ? "valid" : "INVALID");
		framesyncstats_print(&_stats);
	#if 1
		printf("Hex: ");
		for(uint8_t i=0;i<_payload_len &&i<64;i++){
			printf("%02X", _payload[i]);
		}
		printf("\n");
	#endif    
		printf("\nASCII: ");
		for(unsigned int i = 0; i < _payload_len && i < 64; i++) {
			if(_payload[i] >= 32 && _payload[i] <= 126) {
				printf("%c", _payload[i]);
			} else {
				printf(".");
			}
		}
		printf("\n");

		// type-cast, de-reference, and increment frame counter
		unsigned int * counter = (unsigned int *) _userdata;
		(*counter)++;
	
		// В приёмнике
		message_t *received_msg = (message_t*)_payload;
		// received_msg = (message_t*)malloc(sizeof(message_t));
		// if (received_msg == NULL) {
		// 	// Обработка ошибки
		// 	return;
		// }
		// 3. Копируем данные из _payload в новую память
    	// memcpy(received_msg, _payload, sizeof(message_t));
		if (received_msg->dst_addr == MY_ADDRESS) {
			// Это сообщение для меня!
			printf("Received from %d: %s\n", 
				received_msg->src_addr, 
				(char*)received_msg->data);
		} else if(received_msg->rpt_addr == MY_ADDRESS){
			// Это сообщение надо ретранслировать!
			flagRepeater = true;
			printf("Received from %d to %d\n", 
				received_msg->src_addr, received_msg->rpt_addr);
			start=MY_ADDRESS;
			finish=received_msg->dst_addr;
		}
		else{
			printf("Message for %d, ignoring\n", received_msg->dst_addr);
		}
	
	}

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

void convert_adc_buffer(uint16_t *src, float complex *dst, size_t len) {
    uint16_t j = 0;
	for (size_t i = 0; i < len; i+=4) {
        int16_t i_val = (int16_t)(src[i] & 0xFFFF);
        int16_t q_val = (int16_t)(src[i+1] & 0xFFFF);
        
        dst[j++] = ((float)i_val * SCALE) + I * ((float)q_val * SCALE);
    }
}

#define MAXN 7 // максимальное количество вершин

typedef struct {
    int *data;
    int size;
    int capacity;
} Vector;

void vec_init(Vector *);
int vec_push(Vector *, int);
int vec_get(Vector *, int);
void vec_free(Vector *);
void init_graph();
void free_graph();
void print_graph();
void reset_bfs_state();

Vector G[MAXN];
int queue[MAXN];      // очередь для bfs
int L = 0, R = 0;     // размер очереди
bool visited[MAXN];   // для каждой вершины мы будем хранить были ли мы в ней или нет (Добавили ли её в очередь или нет)
int dist[MAXN];       // массив для расстояний до данной вершины из начала
int parent[MAXN];     // хранит в себе откуда мы пришли
int n;

int queue_size(){    // возвращает размер очереди
    return R - L;
}

void queue_push(int x){ // положить эл-т в очередь
    queue[R++] = x;
}

int queue_pop(){        // возвращает число первое из очереди
    return queue[L++];
}

void bfs(int v){
    visited[v] = true; // отмечаем, что вершину v положили в очередь
    queue_push(v);     // собственно, кладём её в очередь
    dist[v] = 0;       // расстояние до неё 0
    while(queue_size() > 0){ // в цикле пока размер очереди больше нуля
        int x = queue_pop(); // достанем очередную вершину
        for(int i=0; i < G[x].size; ++i)   // переберём какие вершины из неё доступны (все вершины, которые у нее в списке смежности)
            if (!visited[G[x].data[i]]){     // если они не посещены (если они не добавлены в очередь фактически)
                visited[G[x].data[i]] = true; // то положим их в очередь
                queue_push(G[x].data[i]);     // добавим в очередь
                dist[G[x].data[i]] = dist[x] + 1; // и расстояние до неё это расстояние до x плюс 1
                parent[G[x].data[i]] = x;         // запоминаем, что мы пришли из x
            }
    }
}

int input_data[MAXN][MAXN] = {
    {0, 1, 0, 0, 1},
    {1, 0, 1, 0, 0},
	{0, 1, 0, 0, 0},
	{0, 0, 0, 0, 0},
	{1, 0, 0, 0, 0},
};

/***************************************************************************//**
 * @brief main
*******************************************************************************/
int main(void)
{

	// Формирование сообщения
    message_t msg;
	msg.src_addr = 0x01;      // Мой адрес
    
    msg.dst_addr = 0x03;      // Адрес получателя
    msg.msg_type = 0x01;      // Тип: текстовое сообщение
    msg.msg_len = strlen("Hello, World!");
    strcpy((char*)msg.data, "Hello, World!");

	init_graph();

    // и начинаем читать матрицу смежностси
    for(int i = 0; i < MAXN; i++) // в каждой строке
		for(int j = 0; j < MAXN; j++){ // в каждом столбце
			int a=input_data[i][j];
			if(a==1)
				vec_push(&G[i], j);
		}

	// print_graph();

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
    // for (i=0; i<64; i++)
    //     payload[i] = rand() & 0xff;

	// Заполнение payload
    memcpy(payload, &msg, sizeof(msg));
    for (int i = sizeof(msg); i < 64; i++) {
        payload[i] = 0;  // Заполняем нулями
    }

    // execute generator and assemble the frame
    framegen64_execute(fg, header, payload, buf);

    // print a few of the generated frame samples to the screen
    for (i=0; i<10; i++)
        printf("%3u : %12.8f + j*%12.8f\n", i, crealf(buf[i]), cimagf(buf[i]));

	// execute synchronizer and receive the entire frame at once
    framesync64_execute(fs, buf, buf_len);
	#if 1
	// выделяем память для DMA (убедитесь, что это согласовано с кешем)
	uint32_t *frame_buffer = (uint32_t*)malloc(buf_len * sizeof(uint32_t));
	if (!frame_buffer) {
		// обработка ошибки
		printf("Error frame_buffer\n");
		return -1;
	}

	// преобразуем данные
	for (i = 0; i < buf_len; i++) {
		// Масштабируем и квантуем
		int16_t i_val = (int16_t)(crealf(buf[i]) * 32767.0f);
		int16_t q_val = (int16_t)(cimagf(buf[i]) * 32767.0f);
		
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
    for (i=0; i<10; i++){
		int16_t i_val = (int16_t)frame_buffer[i] & 0xffff;       // берём маской младший байт, 0xff == 0b11111111
		int16_t q_val = (int16_t)((frame_buffer[i] >> 16) & 0xFFFF);      // младшие байты отсекутся при сдвиге
        
		// printf("%3u : %6d + j*%6d (hex: 0x%04X + j*0x%04X)\n", i, i_val, q_val, (uint16_t)i_val, (uint16_t)q_val);

		// Восстанавливаем float для проверки
		float i_float = (float)i_val / 32767.0f;
		float q_float = (float)q_val / 32767.0f;
		
		printf("%3u : %6d + j*%6d  (float: %+8.6f + j*%+8.6f)\n", 
			i, i_val, q_val, i_float, q_float);
	}

	float complex *rx_samples = (float complex*)malloc(1440 * sizeof(float complex));
	float complex *rx1_samples = (float complex*)malloc(((ADC_BUFFER_SAMPLES * ADC_CHANNELS)/2) * sizeof(float complex));
	convert_rx_buffer(frame_buffer, rx_samples, 1440);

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
	axi_dac_load_custom_data(ad9361_phy->tx_dac, frame_buffer, NO_OS_ARRAY_SIZE(frame_buffer), (uintptr_t)dac_buffer);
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
		.legacy_callback = axi_dmac_default_isr,
	};

	status = no_os_irq_register_callback(irq_desc,
					     XPAR_FABRIC_AXI_AD9361_ADC_DMA_IRQ_INTR, &rx_dmac_callback);
	if(status < 0)
		return status;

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
		.legacy_callback = axi_dmac_default_isr,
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
		.size = LIQUID_FRAME64_LEN * 2 * sizeof(uint32_t),
		// Transfer done flag
		.transfer_done = 0,
		// Signal transfer mode
		.cyclic = CYCLIC, // CYCLIC
		// Address of data source
		.src_addr = (uintptr_t)dac_buffer,
		// Address of data destination
		.dest_addr = 0
	};

	/* Transfer the data. */
	axi_dmac_transfer_start(tx_dmac, &transfer);

	/* Flush cache data. */
	// Xil_DCacheInvalidateRange((uintptr_t)dac_buffer,sizeof(sine_lut_iq));
	Xil_DCacheInvalidateRange((uintptr_t)dac_buffer,sizeof(frame_buffer));

	no_os_mdelay(1000);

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
	axi_dmac_transfer_start(rx_dmac, &read_transfer);

	/* Wait until transfer finishes */
	status = axi_dmac_transfer_wait_completion(rx_dmac, 500);
	if(status < 0)
		return status;

#ifdef XILINX_PLATFORM

	Xil_DCacheInvalidateRange((uintptr_t)adc_buffer, sizeof(adc_buffer));

	printf("DAC_DMA_EXAMPLE: address=%#lx samples=%lu channels=%u bits=%lu\n",
	       (uintptr_t)adc_buffer, NO_OS_ARRAY_SIZE(adc_buffer), rx_adc_init.num_channels,
	       8 * sizeof(adc_buffer[0]));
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
				printf("!ad9361_phy->pdata->ensm_pin_pulse_mode");
			}
		} else {
		#endif
			bool flag = true;
			bool flag2 = true;
			bool flag3 = true;
			while(1) {

				if(flagRepeater){
					flagRepeater=false;
					reset_bfs_state();  // Добавить сброс
					--start; --finish;
					// запускаем bfs
					bfs(start);

					// после того как мы его запустили, по идее мы должны были добраться до финиша
					if (!visited[finish]) // но если финиш не посещённая вершина
						printf("-1\n");
					else{
						//cout << dist[finish] << endl; // иначе просто выводим расстояние
						printf("%d\n", dist[finish]);
						
						if (dist[finish] == 0) // если оно равно нулю
							return 0; // то на этом всё и мы можем спокойно выйти из программы и закончить её
						// но если не 0
						// vector<int> path = {finish}; // изначально положим в него только конечную вершину
						bool flagRepeaterLocal=true;
						Vector path;
						vec_init(&path);
						vec_push(&path, finish);
						while(finish != start){ // а затем в цикле пока конечная вершина не равна начальной
							// будем смотреть откуда мы в неё пришли
							finish = parent[finish];
							// path.push_back(finish); // и эту вершину в path добавлять
							vec_push(&path, finish);
							// тогда в этом векторе path накопятся последняя вершина, предпоследняя вершина, предпредпоследняя вершина и так до 100 
						}
						// всё что в конце надо сделать это вывести этот список задом наперёд
						for(int i = path.size - 1; i >= 0; i--){
							// cout << path[i]+1 << ' '; 
							printf("%d ", vec_get(&path, i)+1);
						}
						printf("\n");
						printf("debug: %d\n", vec_get(&path, path.size - 2)+1);

						//------------------------------------------------------------------------------
						if(flagRepeaterLocal){
							flagRepeaterLocal = false;
					
							msg.src_addr = (uint8_t)vec_get(&path, path.size - 1)+1;
							msg.rpt_addr = (uint8_t)vec_get(&path, path.size - 2)+1;
							msg.dst_addr = (uint8_t)vec_get(&path, 0)+1;

							printf("debug: %d\n", msg.src_addr);
							printf("debug: %d\n", msg.rpt_addr);
							printf("debug: %d\n", msg.dst_addr);

							msg.msg_len = strlen("TEST");
    						strcpy((char*)msg.data, "TEST");

							printf("debug: %d\n", sizeof(msg)); // выводит значние 64

							memcpy(payload, &msg, sizeof(msg)); 
							for (int i = sizeof(msg); i < 64; i++) { // то есть вот здесь ошибка и payload не забивается нулями после моего сообщения
								payload[i] = 0x30;  // Заполняем нулями
							}

							// for (i=0; i<64; i++)
        					// 	payload[i] = 0x30; // rand() & 0xff;

							// execute generator and assemble the frame
							framegen64_execute(fg, header, payload, buf);

							// print a few of the generated frame samples to the screen
							for (unsigned int i=0; i<10; i++)
								printf("%3u : %12.8f + j*%12.8f\n", i, crealf(buf[i]), cimagf(buf[i]));

							// EXECUTE synchronizer and receive the frame in one block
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

							axi_dac_load_custom_data(ad9361_phy->tx_dac, frame_buffer, LIQUID_FRAME64_LEN, (uintptr_t)dac_buffer);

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
							ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_RX);
							ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
							printf("SPI control - RX: %s\n", 
								ensm_mode == ENSM_MODE_RX ? "OK" : "Error");
							no_os_mdelay(1000);
						}
						//------------------------------------------------------------------------------

						// cout << endl;
						printf("\n");

						// Освобождаем память
						vec_free(&path);
					}
				}

				if(flag){
					flag = false;
				#if 1
					ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_ALERT);
					ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
					printf("SPI control - Alert: %s\n",
						ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
					no_os_mdelay(1000);
				#endif	
					//--------------------------------------------------------------------------------------------------
				#if 1
					status = ad9361_set_rx_sampling_freq(ad9361_phy, 3200000UL);
					if(status != 0){
						printf("set_rx_sampling_freq: ERROR!\n");
					}
				#endif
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
					//--------------------------------------------------------------------------------------------------
					//--------------------------------------------------------------------------------------------------
					//--------------------------------------------------------------------------------------------------
					//--------------------------------------------------------------------------------------------------
					uint32_t sampling_freq_hz_rx=777;
					ad9361_get_rx_sampling_freq(ad9361_phy, &sampling_freq_hz_rx);
					printf("sampling_freq_hz_rx: %lu\n", sampling_freq_hz_rx);
					//--------------------------------------------------------------------------------------------------
					no_os_mdelay(1000);
					ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_RX);
					ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
					printf("SPI control - RX: %s\n", 
						ensm_mode == ENSM_MODE_RX ? "OK" : "Error");
					no_os_mdelay(1000);

					int32_t gain_db_0=77;
					int32_t gain_db_1=77;
					ad9361_get_rx_rf_gain(ad9361_phy, 0, &gain_db_0);
					ad9361_get_rx_rf_gain(ad9361_phy, 1, &gain_db_1);
					printf("gain_db_0: %lu\n", gain_db_0);
		//			printf("gain_db_1: %lu\n", gain_db_1);
				}

				/* Read the data from the ADC DMA. */
				axi_dmac_transfer_start(rx_dmac, &read_transfer);

				/* Wait until transfer finishes */
				status = axi_dmac_transfer_wait_completion(rx_dmac, 500);
				if(status < 0)
					return status;
				
				Xil_DCacheInvalidateRange((uintptr_t)adc_buffer, sizeof(adc_buffer));

				// uint16_t adc_buffer[ADC_BUFFER_SAMPLES * ADC_CHANNELS] __attribute__ ((aligned));
				if(flag2){	
					flag2=false;
					for (size_t i = 0; i < 40; i+=4) {
						printf("%3zu : %d + j*%d\n", 
							i, adc_buffer[i], adc_buffer[i+1]);
					}
				}	
				convert_adc_buffer(adc_buffer, rx1_samples, (ADC_BUFFER_SAMPLES * ADC_CHANNELS));
				if(flag3){	
					flag3=false;
					for (i=0; i<10; i++)
        				printf("%3u : %12.8f + j*%12.8f\n", i, crealf(rx1_samples[i]), cimagf(rx1_samples[i]));	
				}
			#if 0
				for (size_t i = 0; i < 10; i++) {
					printf("%3zu : %+12.8f + j*%+12.8f\n", 
						i, crealf(rx_samples[i]), cimagf(rx_samples[i]));
				}
			#endif
				// execute synchronizer and receive the entire frame at once
				framesync64_execute(fs, rx1_samples, (ADC_BUFFER_SAMPLES * ADC_CHANNELS)/2); // делю на 2, потому что не привожу данные с второго канала ацп к float

			#if 0
				if(flag){
					flag = false;
					struct rf_rssi ch0;
					struct rf_rssi ch1;

					ad9361_get_rx_rssi(ad9361_phy, 0, &ch0);
					ad9361_get_rx_rssi(ad9361_phy, 1, &ch1);
		//			printf("ch0: %lu %lu %lu %ld %d\n", ch0.ant, ch0.symbol, ch0.preamble, ch0.multiplier, ch0.duration);
		//			printf("ch1: %lu %lu %lu %ld %d\n", ch1.ant, ch1.symbol, ch1.preamble, ch1.multiplier, ch1.duration);
					printf("rssi: %lu\n", ch0.symbol);
				}
			#endif
			#if 0
				ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_ALERT);
				ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
				printf("SPI control - Alert: %s\n",
				       ensm_mode == ENSM_MODE_ALERT ? "OK" : "Error");
				flag = true;
				no_os_mdelay(1000);
			#endif
			#if 0	
				ad9361_set_en_state_machine_mode(ad9361_phy, ENSM_MODE_TX);
				ad9361_get_en_state_machine_mode(ad9361_phy, &ensm_mode);
				printf("SPI control - TX: %s\n",
				       ensm_mode == ENSM_MODE_TX ? "OK" : "Error");
				no_os_mdelay(1000);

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
	free(rx1_samples);
	free_graph();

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

// Инициализация
void vec_init(Vector *v) {
    v->data = NULL;
    v->size = 0;
    v->capacity = 0;
}

// Добавление элемента
int vec_push(Vector *v, int value) {
    if (v->size >= v->capacity) {
        int new_cap = v->capacity ? v->capacity * 2 : 4;
        int *new_data = realloc(v->data, new_cap * sizeof(int));
        if (!new_data) return -1;  // Ошибка памяти
        v->data = new_data;
        v->capacity = new_cap;
    }
    v->data[v->size++] = value;
    return 0;
}

// Получение элемента
int vec_get(Vector *v, int index) {
    return v->data[index];
}

// Очистка
void vec_free(Vector *v) {
    if (v->data != NULL) {
        free(v->data);
        v->data = NULL;
    }
    v->size = 0;
    v->capacity = 0;
}

void init_graph() {
    for (int i = 0; i < MAXN; i++) {
        vec_init(&G[i]);
    }
}

// Освобождение памяти
void free_graph() {
    for (int i = 0; i < MAXN; i++) {
        vec_free(&G[i]);
    }
}

// Обход
void print_graph() {
    for (int i = 0; i < MAXN; i++) {
        printf("%d: ", i);
        for (int j = 0; j < G[i].size; j++) {
            printf("%d ", vec_get(&G[i], j));
        }
        printf("\n");
    }
}

void reset_bfs_state() {
    for (int i = 0; i < MAXN; i++) {
        visited[i] = false;
        dist[i] = 0;
        parent[i] = -1;
    }
    L = 0;
    R = 0;
}