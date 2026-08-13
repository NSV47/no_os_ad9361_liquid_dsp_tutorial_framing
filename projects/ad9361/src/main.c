/***************************************************************************//**
 *   @file   ad9361/src/main.c
 *   @brief  Implementation of Main Function.
 *   @author 
********************************************************************************
 * 
 * 
*******************************************************************************/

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

#endif // IIO_SUPPORT

#ifdef DAC_DMA_EXAMPLE
#include <string.h>
#endif

/******************************************************************************/
/************************ Variables Definitions *******************************/
/******************************************************************************/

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

int test1_data[MAXN][MAXN] = {
    {0, 1},
    {1, 0},
};

int test2_data[MAXN][MAXN] = {
    {0, 1, 0},
    {1, 0, 1},
    {0, 1, 0},
};

int test3_data[MAXN][MAXN] = {
    {0, 1, 0, 0, 0, 0},
    {1, 0, 1, 0, 0, 0},
	{0, 1, 0, 1, 0, 0},
	{0, 0, 1, 0, 1, 0},
	{0, 0, 0, 1, 0, 1},
    {0, 0, 0, 0, 1, 0},
};

int test4_data[MAXN][MAXN] = {
    {0, 1, 0, 0},
    {1, 0, 0, 0},
	{0, 0, 0, 1},
	{0, 0, 1, 0},
};

int test5_data[MAXN][MAXN] = {
    {0, 1, 1, 1},
    {1, 0, 1, 1},
	{1, 1, 0, 1},
	{1, 1, 1, 0},
};

int test6_data[MAXN][MAXN] = {
    {0, 1, 0, 1, 0},
    {1, 0, 1, 0, 0},
	{0, 1, 0, 0, 1},
	{1, 0, 0, 0, 1},
	{0, 0, 1, 1, 0},
};

int test7_data[MAXN][MAXN] = {
    {0},
};

int test8_data[MAXN][MAXN] = {
    {0, 1, 0, 1, 0, 0, 0},
    {1, 0, 1, 0, 0, 0, 0},
	{0, 1, 0, 0, 0, 0, 0},
	{1, 0, 0, 0, 1, 0, 0},
	{0, 0, 0, 1, 0, 1, 0},
    {0, 0, 0, 0, 1, 0, 1},
    {0, 0, 1, 0, 0, 1, 0},
};

/***************************************************************************//**
 * @brief main
*******************************************************************************/
int main(void)
{
	
	// int n = 5;
	
	init_graph();

	// и начинаем читать матрицу смежностси
    for(int i = 0; i < MAXN; i++) // в каждой строке
		for(int j = 0; j < MAXN; j++){ // в каждом столбце
			int a=test8_data[i][j];
			if(a==1)
				vec_push(&G[i], j);
		}

	// print_graph();

	int start=1, finish=7; // начальная и конечная вершины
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
        // cout << endl;
		printf("\n");

        // Освобождаем память
        vec_free(&path);
    }

	free_graph();

	printf("done.\n");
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