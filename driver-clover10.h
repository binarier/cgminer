#ifndef CLOVER10_H
#define CLOVER10_H
#include <sys/types.h>

#include "clover-driver.h"
#include "PID_v1.h"

#define CLOVER10_PENDING_WORKS 40
#define CLOVER10_MAX_CHAIN_CHIPS 128
#define CLOVER10_VMASK_NUM 4
#define CLOVER10_SPI_DEFAULT_SPEED 1000000

#define CLOVER10_EEPROM_MAGIC 0x42
//version [7:4] major
//version [3:0] minor
#define CLOVER10_EEPROM_VERSION_C10 0x00

#define CLOVER10_EEPROM_VERSION CLOVER10_EEPROM_VERSION_C10

#define CLOVER10_DEFAULT_TEMP_OFFSET 262

#define CLOVER10_CHIP_TUNING_NONCES 300
#define CLOVER10_CHAIN_TUNING_NONCES 8000

#define CLOVER10_FAN_PER_FANCTRL 2

struct _clover_chain_t;
typedef struct _clover_chain clover_chain_t;

typedef struct _clover_fan_control_t
{
	int id;
	bool soft_pwm;
	int pwm_gpio;

	clover_chain_t *chains[10];
	int chains_count;

	pthread_t thread;

	PidType pid;

	bool inversed_polarity;

	bool exit;

	int fan_speed[CLOVER10_FAN_PER_FANCTRL];
	int fan_count;
	int chains_detected;
} clover_fan_control_t;

typedef struct
{
	uint32_t cores;
	uint64_t diff1_nonces;
}clover_yield_item;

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

	struct timeval last_nonce_time;

	//用来标记清空队列
	bool flush;

	float voltage;
	float temp;
	int temp_offset;

	int core_results[CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR];
	char core_status[CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR + 1];
	int yield_nonces;

	uint32_t disabled_core_count;

	//yield
	uint64_t yield_diff1_nonces;	//current diff1 sum from startup
	clover_yield_item yield_table[200];
	int yield_table_head;
	int yield_table_length;
	double yield;
} clover_chip_t;

typedef struct
{
	uint8_t magic;
	uint8_t version;
	uint8_t temp_offsets[CLOVER10_MAX_CHAIN_CHIPS];
	uint8_t reserved[256 - 2 - CLOVER10_MAX_CHAIN_CHIPS - 1];
	uint8_t crc8;
}clover_eeprom_t;

struct _clover_chain
{
	char *name;
	int spi_bus;
	int spi_cs;
	int spi_speed;
	int gpio_reset;
	int gpio_plug;
	char *led;
	int eeprom_addr;
	int board_temp_addr;
	int i2c_bus;
	int power_channel;
	clover_fan_control_t *fan;

	int chip_count;
	int voltage_levels;
	int level_chips;
	int level_voltage_mv;
	int startup_voltage_mv;
	clover_chip_t *chips;
	bool enabled;

	//running
	int spi_fd;
	power_control_t *power;
	pthread_t sensors_n_control_thread;
	uint8_t last_sendwork_chip;	//for round-robin
	PidType voltage_pid;
	pthread_t status_thread;
	pthread_t voltage_thread;
	pthread_t tuning_core_thread;
	pthread_t tuning_global_thread;
	pthread_t yield_sampling_thread;
	float level_voltages[100];
	float level_bias[100];	//level voltage bias for tuning
	bool preheating;	//chain preheating and prevent from sending work
	struct timeval init_time;
	int spi_errors;
	clover_eeprom_t eeprom;
	//sensors and control
	float avg_voltage_mv;
	float avg_temp;
	float min_temp;
	float max_temp;
	float board_temp;
	float power_current;
	float power_voltage;

	//tuning
	int tuning_disabling_count;	//quad-core count
//	struct timeval tuning_nonces[CLOVER10_CHAIN_TUNING_NONCES];
//	int tuning_nonce_head;
//	uint32_t tuning_nonce_length;
	double tuning_diff1_yield;


};

//board utils
bool clover_read_board_temp(clover_chain_t *chain, float *temp);
bool clover_eeprom_read(clover_chain_t *chain, clover_eeprom_t *eeprom);
bool clover_eeprom_write(clover_chain_t *chain, clover_eeprom_t *eeprom);
bool clover_fan_percent(clover_fan_control_t *fan, float percent);
bool clover_soft_pwm_init(int gpio);
bool clover_soft_pwm_set(int gpio, float duty_cycle_percent);
bool clover_hard_pwm_init(int pwm);
bool clover_hard_pwm_set(int pwm,  float duty_cycle_percent);
bool clover_fan_speed_get(uint64_t *fan_speed, int fan_count);

//option variables
extern int opt_clover_spi_speed;
extern int opt_clover_chain_speed;
extern bool  opt_clover_fake_pow;
extern int opt_clover_ntime_offset;
extern int opt_clover_level_chips;
extern int opt_clover_voltage_levels;
extern int opt_clover_device_diff;
extern int opt_clover_pool_interval_ms;
extern int opt_clover_device_freq;
extern bool opt_clover_dump_work;
extern int opt_clover_chains;
extern bool opt_clover_dummy_power;
extern char *opt_clover_status;
extern int opt_voltage_sample_interval_us;
extern int opt_clover_core_powerup_delay_ms;
extern int opt_clover_level_voltage_mv;
extern int opt_clover_level_voltage_start_mv;
extern float opt_clover_voltage_p;
extern float opt_clover_voltage_i;
extern float opt_clover_voltage_d;
extern int opt_clover_voltage_sample_interval_ms;
extern float opt_clover_freq_bias;
extern float opt_clover_target_temp;
extern bool opt_clover_update_eeprom;
extern bool opt_clover_no_global_tuning;
extern unsigned int opt_clover_closing_core;
extern float opt_clover_closing_voltage_bias;
extern uint32_t opt_clover_device_mask;
extern float opt_clover_tuning_factor;
extern int opt_clover_fan_speed_threshold;
extern int opt_clover_fan_pwm_khz;
extern int opt_clover_fan_min;
extern char *opt_clover_profile;
#endif
