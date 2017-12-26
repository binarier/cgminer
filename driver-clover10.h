#ifndef CLOVER10_H
#define CLOVER10_H

#define MAX_CMD_LENGTH 100

#define CMD_WRITE_REG 0x81
#define CMD_READ_REG 0x42
#define CMD_WRITE_WORK 0x24
#define CMD_WRITE_WORK_WITH_FLUSH 0x5a
#define CMD_READ_NONCE 0x18

#define CLOVER10_SPI_DUMMY_MAX 4

#define CLOVER10_WORK_FIFO_LENGTH 128
#define CLOVER10_SPI_RETRY_COUNT 3
#define CLOVER10_CORES_PER_CHIP 100
#define CLOVER10_PENDING_WORKS 100

#define CLOVER10_MAX_CHIPS_PER_CHAIN 100

typedef struct
{
	uint8_t midstate0;
	uint8_t midstate1;
	uint32_t nonce;
} clover_result_t;

typedef struct
{
	//configuration part
	char *name;
	uint8_t id;
	int spi_bus;
	int spi_cs;
	uint32_t device_diff;
	uint32_t device_freq;

	//working part
	bool enabled;
	struct spi_ctx *spi_ctx;
	pthread_mutex_t *spi_mutex;
	uint8_t rxfifo;
	uint8_t txfifo;
	int last_work_id;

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
#endif
