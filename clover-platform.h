#ifndef CLOVER_PLATFORM_H
#define CLOVER_PLATFORM_H

#include <sys/types.h>
#include "miner.h"
#include "clover-driver.h"
#include "PID_v1.h"

#define CLOVER_SPI_DEFAULT_SPEED 1000000

#define CLOVER10_PENDING_WORKS 40
#define CLOVER10_MAX_CHAIN_CHIPS 128
#define CLOVER10_VMASK_NUM 4
#define CLOVER10_SPI_DEFAULT_SPEED 1000000

#define CLOVER10_DEFAULT_TEMP_OFFSET 262

struct _clover_chain_t;
typedef struct _clover_chain clover_chain_t;

typedef struct _clover_fan_control_t
{
	//config
	int pwm_chip;
	int pwm_id;
	float pid_p;
	float pid_i;
	float pid_d;
	bool inversed_polarity;
	char *speed_counter;
	int fan_count;
	int magnatic_poles;	// counter divider = mp / 2
	clover_chain_t *chains[100];		//point to pointer array of chains, terminated by NULL

	//runtime
	bool exit;
	pthread_t control_thread;
	pthread_t speed_thread;
	PidType pid;
	int fan_speed[100];
} clover_fan_control_t;

typedef struct
{
	uint32_t cores;
	uint32_t freq;
	uint64_t diff1_nonces;
}clover_yield_item;

typedef struct
{
	//configuration part
	char name[20];
	uint8_t id;
	int tuning_freq_bias;

	//working part
	uint32_t device_diff;
	uint32_t device_freq;
	bool enabled;
	uint64_t core_mask;
	int pll;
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

	int spi_error;

	//yield
	uint64_t yield_diff1_nonces;	//current diff1 sum from startup
	clover_yield_item yield_table[1000];
	int yield_table_tail;
	int yield_table_length;
	double yield_short_term;
	double yield_long_term;
	bool yield_warned;
	pthread_mutex_t yield_mutex;
} clover_chip_t;

struct _clover_chain
{
	char *name;
	int spi_bus;
	int spi_cs;
	int spi_speed;
	int gpio_reset;
	int gpio_plug;
	int gpio_cfg;
	char *led;
	int eeprom_addr;
	int board_temp_addr;
	int i2c_bus;
#if defined(USE_SLT2008)
	int gpio_base;
	uint8_t power_addr;
	uint8_t power_channel;
#endif

	int chip_count;
	int voltage_levels;
	int level_chips;
	int level_voltage_mv;
	int startup_voltage_mv;
	clover_chip_t *chips;
	bool enabled;

	//runtime
	int spi_fd;
	uint8_t last_sendwork_chip;	//for round-robin
	pthread_t status_thread;
	pthread_t tuning_core_thread;
	pthread_t tuning_global_thread;
	float level_voltages[100];
	float level_bias[100];	//level voltage bias for tuning
	PidType level_bias_pid[100];
	bool preheating;	//chain preheating and prevent from sending work
	struct timeval init_time;
	float spi_errors;		//float for speed control
	clover_eeprom_t eeprom;
	//sensors and control
	float avg_voltage_mv;
	float avg_temp;
	float min_temp;
	float max_temp;
	float board_temp;
#if defined(USE_SLT2008)
	power_control_t *power;
#endif

	//tuning
	double tuning_diff1_yield;
};

typedef struct
{
	//config
	PidType pid;
	char *name;
	clover_chain_t *chains[100];	//point to pointer array of chains, terminated by NULL
	float pid_p;
	float pid_i;
	float pid_d;
	float max_voltage_mv;
	float min_voltage_mv;
	float boot_setpoint_mv;
	float boot_output_mv;

	//runtime
	power_control_t *power;
	float power_current;
	float output_voltage_mv;
	pthread_mutex_t ref_mutex;		//for reference counter
	int ref_counter;
}voltage_control_t;

typedef struct
{
	char model_code;
	int voltage_levels;
	int level_chips;
}clover_board_type_t;


typedef struct
{
	char *setup_code;
	clover_board_type_t *board_type;
	int board_count;
	int bin;
	int power_limit;
	int chip_voltage;
	int class;
	float hashpower;
}clover_miner_setup_t;

//board utils
bool clover_read_board_temp(clover_chain_t *chain, float *temp);
//bool clover_eeprom_read(clover_chain_t *chain, clover_eeprom_t *eeprom);
//bool clover_eeprom_write(clover_chain_t *chain, clover_eeprom_t *eeprom);

bool clover_led_set(const char *led_name, const char *property, const char *value);

bool clover_fan_init(clover_fan_control_t fans[], int count);
bool clover_fan_speed_is_low(clover_fan_control_t *fan);
bool clover_fan_percent(clover_fan_control_t *fan, float percent);
bool clover_fan_shutdown(clover_fan_control_t *fan);
void clover_fan_disable_chains(clover_fan_control_t *fan);

void *clover_voltage_control(void *v);
int clover_voltage_control_decref(voltage_control_t *vc);
int clover_voltage_control_incref(voltage_control_t *vc);
bool clover_voltage_running(voltage_control_t *vc);

bool clover_setup_chains(clover_chain_t chains[]);
bool clover_wait_for_cooling(clover_chain_t chains[], float target_temp);
bool clover_bringup_chain(clover_chain_t *chain, int adjust_threshold_mv, bool bypass_pll24m);
void clover_flush_work(struct cgpu_info *cgpu);
bool clover_queue_full(struct cgpu_info *cgpu);
void clover_zero_stats(struct cgpu_info *cgpu);
void clover_dump_work(struct work *work);

//option variables
extern int opt_clover_rx_fifo_length;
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
extern char *opt_clover_clk0;
extern char *opt_clover_clk1;
extern int opt_clover_power_limit_w;
extern int opt_clover_staging_freq;
extern int opt_clover_chip_class;
extern int opt_clover_spi_error_threshold;
extern bool opt_clover_update_eeprom;
extern int opt_clover_fan_speed_threshold; /* rpm */
extern char *opt_clover_status;
extern char *opt_clover_clk0;
extern char *opt_clover_clk1;
extern bool opt_clover_no_global_tuning;
extern int opt_clover_board_temp_min;
extern int opt_clover_board_temp_max;
extern int opt_clover_target_temp;
extern int opt_clover_chip_temp_max;
extern uint32_t opt_clover_device_mask;
extern int opt_clover_ntime_offset;
extern int opt_clover_spi_speed;
extern int opt_clover_chain_speed;
extern int opt_clover_core_powerup_delay_ms;
extern int opt_clover_voltage_sample_interval_ms;
extern int opt_clover_fan_min;
extern int opt_clover_core_tuning_interval_ms;
extern int opt_clover_tuning_file_interval_ms;
extern bool opt_clover_debug;
extern int opt_clover_wl_boost;
#endif
