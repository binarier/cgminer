#ifndef CLOVER10_H
#define CLOVER10_H

#include "spi-context.h"

#define MAX_CMD_LENGTH 100
#define CMD_WRITE_REG 0x81
#define CMD_READ_REG 0x42
#define CMD_WRITE_WORK 0x24
#define CMD_WRITE_WORK_WITH_FLUSH 0x5a
#define CMD_READ_NONCE 0x18

#define CLOVER10_SPI_DUMMY_MAX 4

#define CLOVER10_WORK_FIFO_LENGTH 128
#define CLOVER10_SPI_RETRY_COUNT 3
#define CLOVER10_CORES_PER_CHIP 63
#define CLOVER10_PENDING_WORKS 40
#define CLOVER10_MAX_CHIPS 1

#define CLOVER10_XTAL_FREQ 24000000
#define CLOVER10_SPI_DEFAULT_SPEED 1000000

#define CLOVER10_WORK_QUEUE_LENGTH 10

typedef struct
{
	uint8_t midstate0;
	uint8_t midstate1;
	uint32_t nonce;
	uint32_t ntime;
} clover_result_t;

//typedef struct
//{
//	uint64_t nonce2a;
//	uint8_t midstate_a[32];
//	uint8_t merkle_root_a[32];
//	uint64_t nonce2b;
//	uint8_t midstate_b[32];
//	uint8_t merkle_root_b[32];
//
//	uint8_t data[12];
//
//	struct work *seed_work;
//
//	bool valid;
//
//}clover_work_t;

typedef struct _clover_chain clover_chain_t;

typedef struct
{
	//configuration part
	char name[20];
	uint8_t id;
	uint32_t device_diff;
	uint32_t device_freq;
	clover_chain_t *chain;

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

	//stat
	int stat_auto_restart;
	int stat_err_invalid;
	int stat_err_not_found;
	int stat_ok_result;

} clover_chip_t;

typedef struct _clover_chain
{
	char *name;
	struct spi_config spicfg;
	pthread_mutex_t *spimutex;
	int gpio_reset;
	int gpio_power;
	int gpio_plug;

	struct spi_ctx *spi_ctx;

	int chip_count;
	clover_chip_t *chips;

} clover_chain_t;

typedef struct
{
	int freq;
	int p;
	int m;
	int s;
}clover_pll_t;

extern int opt_clover_spi_speed;
extern int opt_clover_chain_speed;
extern bool  opt_clover_fake_pow;
extern int opt_clover_ntime_offset;
extern int opt_clover_chips_per_chain;
extern int opt_clover_device_diff;
extern int opt_clover_pool_interval_ms;
extern int opt_clover_device_freq;
#endif
