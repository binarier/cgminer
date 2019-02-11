#ifndef CLOVER10_H
#define CLOVER10_H

#define CLOVER10_CORES_PER_CHIP 63
#define CLOVER10_PENDING_WORKS 40
#define CLOVER10_MAX_CHIPS 63
#define CLOVER10_VMASK_NUM 4
#define CLOVER10_SPI_DEFAULT_SPEED 1000000

#define CLOVER10_WORK_QUEUE_LENGTH 10

typedef struct
{
	//configuration part
	char name[20];
	uint8_t id;
	uint32_t device_diff;
	uint32_t device_freq;

	//working part
	bool enabled;
	uint8_t rxfifo;
	uint8_t txfifo;
	int next_work_index;

	struct work *works[CLOVER10_PENDING_WORKS];

	uint32_t core_errors[CLOVER10_CORES_PER_CHIP];
	uint32_t core_results[CLOVER10_CORES_PER_CHIP];

	struct timeval last_nonce_time;

	//用来标记清空队列
	bool flush;

} clover_chip_t;

typedef struct _clover_chain
{
	char *name;
	pthread_mutex_t *spimutex;
	int spi_bus;
	int spi_cs;
	int spi_speed;
	int gpio_reset;
	int gpio_plug;
	int gpio_cs;    //使用普通gpio当做cs


	int chip_count;
	clover_chip_t *chips;

	int spi_fd;
} clover_chain_t;

extern int opt_clover_spi_speed;
extern int opt_clover_chain_speed;
extern bool  opt_clover_fake_pow;
extern int opt_clover_ntime_offset;
extern int opt_clover_chips_per_chain;
extern int opt_clover_device_diff;
extern int opt_clover_pool_interval_ms;
extern int opt_clover_device_freq;
extern bool opt_clover_dump_work;
extern int opt_clover_chains;
#endif
