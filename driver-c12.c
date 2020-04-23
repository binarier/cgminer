#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <netinet/in.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <syslog.h>
#include <unistd.h>
#include <semaphore.h>
#include <math.h>
#include <dirent.h>

#include "config.h"

#include "logging.h"
#include "miner.h"
#include "spi-context.h"
#include "util.h"
#include "sha2.h"

#include "clover-platform.h"

int opt_clover_rx_fifo_length = 8;
int opt_clover_device_diff = 128;
float opt_clover_tuning_factor = 0.99;
int opt_clover_chain_retries = 4;
int opt_clover_chain_retry_interval_s = 3;
int opt_yield_sampling_interval_ms = 1000;
int opt_yield_sampling_window = 180;
int opt_chain_power_limit = 3100;
int opt_power_i2c_bus = 0;
bool opt_global_tuning_tracking = false;
int opt_clover_chip_class = 0;
int opt_clover_chains = 4;
char *opt_clover_tuning_file = "/etc/clover-tuning";
int opt_clover_tuning_file_interval_ms = 1000 * 1000;	//1000s
float opt_clover_max_spi_error_rate_ps = 1;	//per second
int opt_clover_core_tuning_interval_ms = 1000;
float opt_clover_freq_bias_rate = 0.05;
int opt_clover_core_tuning_freq_step = 3;

extern bool no_work;

bool shot_running_led = false;


uint64_t opt_clks;

#define RUNNING_LED "ctrl_led_green"
#define ERROR_LED "ctrl_led_red"

int g_effective_cores = 0;

#define TUNING_FILE_VERSION 0x2
#define TUNING_FILE_MAX_CHAIN_COUNT 10
#define TUNING_FILE_MAX_LEVEL_COUNT 50
#define TUNING_FILE_MAX_CHIP_COUNT 200

typedef struct
{
	int sample_time_ms;
	FloatType p;
	FloatType i;
	FloatType d;
	PidDirectionType direction;
	FloatType min;
	FloatType max;
} __attribute__((packed)) tuning_param_t;

typedef struct
{
	uint32_t version;

	//global voltage tuning
	int voltage_levels;
	int level_chips;
	int device_freq;
	int level_voltage_mv;
	int target_temp;
	uint64_t core_mask;
	tuning_param_t global_param;
	tuning_param_t level_bias_param;

	//runtime values
	FloatType global_input;
	FloatType global_output;

	struct {
		clover_serial_t serial;
		FloatType level_bias_input[TUNING_FILE_MAX_LEVEL_COUNT];
		FloatType level_bias_output[TUNING_FILE_MAX_LEVEL_COUNT];
		int chip_freq_bias[TUNING_FILE_MAX_CHIP_COUNT];
	} __attribute__((packed)) chain_data[TUNING_FILE_MAX_CHAIN_COUNT];

	crc crc8;
} __attribute__((packed)) tuning_file_t;

tuning_param_t g_global_tuning = {
	.sample_time_ms = 5000,
	.p = 0,
	.i = 0.002 * 100,
	.d = 0.02,
	.direction = PID_Direction_Direct,
	.min = -10,		//max 10mV lower, will be adjusted if chip_class is not zero
	.max = 10,		//max 10mV higher
};

tuning_param_t g_level_bias = {
	// p: 5mV / 100%; 0.005 V / 100%;
	// i: 1mV / 60s ; 0.001 V / 60s = 0.001 V / (60 * 10) 100 ms
	.sample_time_ms = 100,
	.p = 0.005,
	.i = 0.001 / 600 * 100,
	.d = 0,
	.direction = PID_Direction_Reverse,
	.min = -0.015,
	.max = 0.016,
};

PidType g_global_pid = {0};

// hardware layout
static clover_chain_t c12_chains[] = {
		{.name = "1",  .gpio_reset = 32 * 6 + 0, .gpio_cfg = 32 * 6 + 4, .gpio_plug = 32 * 4 + 1,		.spi_bus = 1,	.spi_cs = 0, .i2c_bus = 0, .led = "hash_led0", .eeprom_addr = 0x50, .board_temp_addr = 0x48,},
		{.name = "2",  .gpio_reset = 32 * 6 + 1, .gpio_cfg = 32 * 6 + 5, .gpio_plug = 32 * 4 + 3,       .spi_bus = 1,	.spi_cs = 1, .i2c_bus = 0, .led = "hash_led1", .eeprom_addr = 0x51, .board_temp_addr = 0x49,},
		{.name = "3",  .gpio_reset = 32 * 6 + 2, .gpio_cfg = 32 * 6 + 6, .gpio_plug = 32 * 4 + 5,		.spi_bus = 1,	.spi_cs = 2, .i2c_bus = 0, .led = "hash_led2", .eeprom_addr = 0x52, .board_temp_addr = 0x4a,},
		{.name = "4",  .gpio_reset = 32 * 6 + 3, .gpio_cfg = 32 * 6 + 7, .gpio_plug = 32 * 4 + 7,		.spi_bus = 1,	.spi_cs = 3, .i2c_bus = 0, .led = "hash_led3", .eeprom_addr = 0x53, .board_temp_addr = 0x4b,},
		{},
};

static voltage_control_t g_voltage_control = {
	.name = "global",
	.pid_p = 25, .pid_i = 6, .pid_d = 0.5,
	.min_voltage_mv = 11000, .max_voltage_mv = 16500,	//g1303
	.chains = {
		&c12_chains[0], &c12_chains[1], &c12_chains[2], &c12_chains[3], NULL,	//NULL for array guard
	},
	.ref_mutex = PTHREAD_MUTEX_INITIALIZER,
};

static clover_fan_control_t cooling_fans[] = {
	{
		.pwm_chip = 0, .pwm_id = 0, .inversed_polarity=true,
		.fan_count = 2, .speed_counter = "/dev/gpio-counter", .magnatic_poles = 8,
		.pid_p = 10, .pid_i = 0.5, .pid_d = 0.5,
		.chains = {&c12_chains[0], &c12_chains[1], &c12_chains[2], &c12_chains[3], NULL,	} //NULL for array guard
	},
};

static pthread_t g_voltage_thread;
static pthread_t g_yield_sampling_thread;
static pthread_t g_time_shift_monitor_thread;
static power_control_t *g_power;

static void *core_tuning(void *v);

static void _log(int prio, const char *fmt, ...) {
	if (opt_clover_debug && (opt_debug || prio != LOG_DEBUG)) {
		if (use_syslog || opt_log_output || prio <= opt_log_level) {
			char tmp42[LOGBUFSIZ];
			va_list args;
			va_start(args, fmt);
			vsnprintf(tmp42, sizeof(tmp42), fmt, args);
			va_end(args);
			_applog(prio, tmp42, false);
		}
	}
}

static void *running_led_control(void *v)
{
	RenameThread("led_run");

	clover_led_set(ERROR_LED, "trigger", "none");
	clover_led_set(RUNNING_LED, "trigger", "oneshot");
	clover_led_set(RUNNING_LED, "invert", "1");

	while(42)
	{
		if (shot_running_led)
		{
			clover_led_set(RUNNING_LED, "shot", "1");
			shot_running_led = false;
		}
		cgsleep_ms(2000);
	}
	return NULL;
}

static void setup_pid(PidType *pid, tuning_param_t *param)
{
	PID_init(pid, param->p, param->i, param->d, param->direction);
	PID_SetSampleTime(pid, param->sample_time_ms);
	PID_SetOutputLimits(pid, param->min, param->max);
}

static inline void light_error_led()
{
	clover_led_set(ERROR_LED, "trigger", "timer");
}

static void *yield_sampling(void *v)
{
	clover_chain_t **chains = v;

	RenameThread("sample");
	while (42)
	{
		cgsleep_ms(opt_yield_sampling_interval_ms);
		if (no_work)
			continue;
		for (clover_chain_t **p=chains; *p; p++)
		{
			clover_chain_t *chain = *p;

			if (!chain->enabled)
				continue;

			for (int i=0; i<chain->chip_count; i++)
			{
				clover_chip_t *chip = &chain->chips[i];

				pthread_mutex_lock(&chip->yield_mutex);
				int index = chip->yield_table_tail;//(chip->yield_table_head + chip->yield_table_length) % COUNTOF(chip->yield_table);
				chip->yield_table[index].freq = chip->device_freq;
				chip->yield_table[index].cores = g_effective_cores;
				chip->yield_table[index].diff1_nonces = chip->yield_diff1_nonces;

//				applog(LOG_WARNING, "xxx:%d, %d, %d", chip->yield_table[index].freq, chip->yield_table[index].cores, chip->yield_table[index].diff1_nonces);

				if (chip->yield_table_length < COUNTOF(chip->yield_table))
					chip->yield_table_length++;

				chip->yield_table_tail = (chip->yield_table_tail + 1) % COUNTOF(chip->yield_table);
				pthread_mutex_unlock(&chip->yield_mutex);
			}
		}
	}
	return NULL;
}

static double yield_table_window(clover_chip_t *chip, clover_yield_item yield_table[], int yield_table_tail, int yield_table_length, int window)
{
	if (yield_table_length < window / 10)
		return -1;

	int length = COUNTOF(chip->yield_table);

	uint64_t hashes = 0;
	int p = (yield_table_tail - 1 + length) % length;
	uint64_t diff1_end = yield_table[p].diff1_nonces;
	uint64_t diff1_start;
	for (int j=0;j<MIN(yield_table_length - 1, window);j++)
	{
		hashes += (uint64_t)yield_table[p].cores * CLOVER_MULTI_CORE_FACTOR * yield_table[p].freq * 1000000 * opt_yield_sampling_interval_ms / 1000;
		p = (p - 1 + length) % length;
	}
	diff1_start = yield_table[p].diff1_nonces;	//the one just before the window start

	uint64_t diff1 = diff1_end - diff1_start;

	if (hashes)
		return 	(double)(diff1 << 32) / hashes;
	else
		return -1;
}

static bool tuning_file_read(tuning_file_t *tuning_file, clover_chain_t *chains)
{
	ssize_t n;
	if (!file_readall(opt_clover_tuning_file, (char *)tuning_file, sizeof(tuning_file_t), &n))
	{
		applog(LOG_WARNING, "tuning file %s not found or can't be read", opt_clover_tuning_file);
		return false;
	}

    if (n != sizeof(tuning_file_t))
    {
    	applog(LOG_WARNING, "tuning file size mismatch %d / %d, using new", (int)n, (int)sizeof(tuning_file_t));
    	return false;
    }

    crc crc_read = crcFast((char *)tuning_file, sizeof(tuning_file_t) - sizeof(crc));
    if (crc_read != tuning_file->crc8)
    {
    	applog(LOG_WARNING, "tuning file crc mismatch %02x / %02x, using new", crc_read, tuning_file->crc8);
    	return false;
    }

    if (tuning_file->version != TUNING_FILE_VERSION)
    {
    	applog(LOG_WARNING, "tuning file version mismatch %08x / %08x, using new", tuning_file->version, TUNING_FILE_VERSION);
    	return false;
    }

    if (memcmp(&tuning_file->global_param, &g_global_tuning, sizeof(tuning_param_t)))
    {
    	applog(LOG_WARNING, "tuning file global param mismatch, using new");
    	return false;
    }

    if (memcmp(&tuning_file->level_bias_param, &g_level_bias , sizeof(tuning_param_t)))
    {
    	applog(LOG_WARNING, "tuning file level bias param mismatch, using new");
    	return false;
    }

    if (tuning_file->voltage_levels != opt_clover_voltage_levels)
    {
    	applog(LOG_WARNING, "tuning file voltage levels mismatch %d / %d, using new", tuning_file->voltage_levels, opt_clover_voltage_levels);
    	return false;
    }

    if (tuning_file->level_chips != opt_clover_level_chips)
    {
    	applog(LOG_WARNING, "tuning file voltage levels mismatch %d / %d, using new", tuning_file->level_chips, opt_clover_level_chips);
    	return false;
    }

    if (tuning_file->level_voltage_mv != opt_clover_level_voltage_mv)
    {
    	applog(LOG_WARNING, "tuning file level voltage mismatch %d / %d, using new", tuning_file->level_voltage_mv, opt_clover_level_voltage_mv);
    	return false;
    }

    if (tuning_file->device_freq != opt_clover_device_freq)
    {
    	applog(LOG_WARNING, "tuning file device frequency mismatch %d / %d, using new", tuning_file->device_freq, opt_clover_device_freq);
    	return false;
    }

    if (tuning_file->target_temp != opt_clover_target_temp)
    {
    	applog(LOG_WARNING, "tuning file target temperature mismatch %d / %d, using new", tuning_file->target_temp, opt_clover_target_temp);
    	return false;
    }
    if (tuning_file->core_mask != opt_clks)
    {
    	applog(LOG_WARNING, "tuning file core mask mismatch %" PRIX64 " / %" PRIX64 ", using new", tuning_file->core_mask, opt_clks);
    	return false;
    }

    int i=0;
    for (clover_chain_t *chain = chains; chain->name && i < COUNTOF(tuning_file->chain_data); chain++, i++)
    {
    	if (!chain->enabled)
    		continue;
    	if (memcmp(&chain->eeprom.header.serial, &tuning_file->chain_data[i].serial, sizeof(clover_serial_t)))
    	{
    		applog(LOG_WARNING, "chain %s serial mismatch %.*s / %.*s, using new",
    				chain->name,
    				(int)sizeof(clover_serial_t), (char *)&tuning_file->chain_data[i].serial,
					(int)sizeof(clover_serial_t), (char *)&chain->eeprom.header.serial);
    		return false;
    	}

    	for (int j=0;j<chain->chip_count;j++)
    	{
    		int bias = tuning_file->chain_data[i].chip_freq_bias[j];
    		if (abs(bias) > opt_clover_device_freq * opt_clover_freq_bias_rate)
    		{
    			applog(LOG_ERR, "chip freq bias data out of range:%d", bias);
    			return false;
    		}
    		chain->chips[j].tuning_freq_bias = bias;
    	}
    }

	applog(LOG_WARNING, "valid tuning file %s loaded", opt_clover_tuning_file);

    return true;
}

static bool tuning_file_write()
{
	tuning_file_t tuning = {0};
	tuning.version = TUNING_FILE_VERSION;
	tuning.voltage_levels = opt_clover_voltage_levels;
	tuning.level_chips = opt_clover_level_chips;
	tuning.device_freq = opt_clover_device_freq;
	tuning.level_voltage_mv = opt_clover_level_voltage_mv;
	tuning.target_temp = opt_clover_target_temp;
	tuning.core_mask = opt_clks;
	memcpy(&tuning.global_param, &g_global_tuning, sizeof(tuning_param_t));
	memcpy(&tuning.level_bias_param, &g_level_bias, sizeof(tuning_param_t));

	tuning.global_input = g_global_pid.myInput;
	tuning.global_output = g_global_pid.myOutput;

	int i=0;
	for (clover_chain_t *chain = c12_chains; chain->name && i < COUNTOF(tuning.chain_data); chain++, i++)
    {
    	if (!chain->enabled)
    		continue;
    	memcpy(&tuning.chain_data[i].serial, &chain->eeprom.header.serial, sizeof(clover_serial_t));
    	for (int j=0;j<chain->voltage_levels;j++)
    	{
    		tuning.chain_data[i].level_bias_output[j] = chain->level_bias[j];
    	}

    	for (int j=0;j<chain->chip_count;j++)
    	{
    		tuning.chain_data[i].chip_freq_bias[j] = chain->chips[j].device_freq - opt_clover_device_freq;
    	}
    }

    tuning.crc8 = crcFast((char *)&tuning, sizeof(tuning) - sizeof(crc));

    return file_writeall(opt_clover_tuning_file, (char *)&tuning, sizeof(tuning));
}


static void v33_reset()
{
	//A64 board patch to avoid I2C hanging situation
	char *enable_filename = "/sys/class/regulator/regulator.10/enable";
	if (access(enable_filename, W_OK) == 0)
	{
		applog(LOG_WARNING, "Restarting perpherial power supply for hashboard");
		echofile(enable_filename, "0");
		cgsleep_ms(300);
		echofile(enable_filename, "1");
		cgsleep_ms(300);
	}
}

static void *time_shift_monitor(void *v)
{
	struct timeval last, now;
	cgtime(&last);
	while (42)
	{
		cgsleep_ms(1000 * 60);
		cgtime(&now);
		double shift = tdiff(&now, &last);

		if (fabs(shift) > 3600)
		{
			applog(LOG_WARNING, "time shift detected (%.0lfs), zeroing stats", shift);
			zero_stats();
		}
		memcpy(&last, &now, sizeof(last));
	}
}

static void *global_tuning(void *v)
{
	voltage_control_t *vc = v;

	RenameThreadF("global_tuning");

	applog(LOG_INFO,"Opening cores");

	float start_mv = vc->boot_setpoint_mv;
	float voltage_step_mv = start_mv - (opt_clover_level_voltage_mv + g_global_pid.myOutput);
	voltage_step_mv /= CLOVER_CORES_PER_CHIP;
	for (int i = 0;i < CLOVER_CORES_PER_CHIP;i++)
	{
		for (clover_chain_t **p = vc->chains; *p; p++)
		{
			clover_chain_t *chain = *p;
			for (int col=0;chain->enabled && col<chain->level_chips;col++)
			{
				for (int row=0;chain->enabled && row<chain->voltage_levels;row++)
				{
					int j = row * chain->level_chips + col;
					clover_chip_t *chip = &chain->chips[j];

					chip->core_mask <<=1;
					chip->core_mask |= 1;

					if (!clover_set_coremask(chain->spi_fd, chip->id, chip->core_mask & opt_clks))
					{
						applog(LOG_WARNING, "[%s.%s] set core mask failed, ignored",chain->name, chip->name);
						usleep(100000);
						continue;
					}

					chip->disabled_core_count--;

					if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 1))
					{
						applog(LOG_WARNING, "[%s.%s] get voltage failed, ignored",chain->name, chip->name);
						usleep(100000);
						continue;
					}

					if (opt_clover_core_powerup_delay_ms > 0)
						cgsleep_ms(opt_clover_core_powerup_delay_ms);
				}
			}
		}
		if (clover_voltage_running(vc))
			applog(LOG_NOTICE, "core %d started", i);
		vc->pid.mySetpoint -= voltage_step_mv;
		cgsleep_ms(5);
	}
	cgsleep_ms(1000);

	applog(LOG_NOTICE,"Boosting from staging frequency %d", opt_clover_staging_freq);
	float freq_step = 0.1;
	bool freq_changing;
	//for (int freq = opt_clover_staging_freq;clover_voltage_running(vc) && (freq <= opt_clover_device_freq);freq += freq_step)
	int freq = opt_clover_staging_freq;
	do
	{
		freq_changing = false;

		applog(LOG_NOTICE, "Freq %d M", freq);
		for (clover_chain_t **p = vc->chains; *p; p++)
		{
			clover_chain_t *chain = *p;
			for (int col=0;chain->enabled && col<chain->level_chips;col++)
			{
				for (int row=0;chain->enabled && row<chain->voltage_levels;row++)
				{
					int j = row * chain->level_chips + col;
					clover_chip_t *chip = &chain->chips[j];

					if (chip->device_freq >= opt_clover_device_freq + chip->tuning_freq_bias)
						continue;

					int newfreq = MIN(freq, opt_clover_device_freq + chip->tuning_freq_bias);

					int newpll = 1 - chip->pll;
					if (!clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) ||
						!clover_switch_pll(chain->spi_fd, chip->id, newpll)) {
						applog(LOG_ERR, "%s set pll failed, freq %u, bias %d, disable chain", chip->name, chip->device_freq, chip->tuning_freq_bias);
						chain->enabled = false;
						light_error_led();
						continue;
					}

					chip->pll = newpll;

					//back
					newpll = 1 - chip->pll;
					if (!clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) ||
						!clover_switch_pll(chain->spi_fd, chip->id, newpll)) {
						applog(LOG_ERR, "%s set rpll failed, freq %u, bias %d, disable chain", chip->name, chip->device_freq, chip->tuning_freq_bias);
						chain->enabled = false;
						light_error_led();
						continue;
					}

					chip->pll = newpll;
					chip->device_freq = newfreq;

					if (opt_clover_core_powerup_delay_ms > 0)
						cgsleep_ms(opt_clover_core_powerup_delay_ms);

					freq_changing = true;
				}
			}
		}
		cgsleep_us(100);

		freq *= 1 + freq_step;
	} while(clover_voltage_running(vc) && freq_changing);

	struct timeval preheat_start;
	cgtime(&preheat_start);
    uint64_t c = 0;//to reduce log
	while(clover_voltage_running(&g_voltage_control))
	{
		float avg_temp = 0;
		int avg_count = 0;
		for (clover_chain_t **p = vc->chains; *p; p++)
		{
			clover_chain_t *chain = *p;
			if (chain->enabled)
			{
				avg_temp += chain->avg_temp;
				avg_count++;
			}
		}
		if (avg_count)
			avg_temp /= avg_count;

		if (c++ % 10 == 0)
			applog(LOG_WARNING, "waiting for %d C to enter auto voltage control, current %.1f C", opt_clover_target_temp, avg_temp);
		struct timeval now;
		cgtime(&now);

		if (tdiff(&now, &preheat_start) > 120 || avg_temp > opt_clover_target_temp)
		{
			zero_stats();
			for (clover_chain_t **p = vc->chains; *p; p++)
			{
				clover_chain_t *chain = *p;
				chain->preheating = false;
			}
			break;
		}
		cgsleep_ms(2000);
	}

	if (!clover_voltage_running(&g_voltage_control)) {
		applog(LOG_NOTICE, "all chain disabled, exit global tuning");
		return NULL;
	}

	//voltage_check(chain);

	pthread_create(&g_yield_sampling_thread, NULL, yield_sampling, vc->chains);
	pthread_create(&g_time_shift_monitor_thread, NULL, time_shift_monitor, NULL);
	for (clover_chain_t *chain = c12_chains; chain->name; chain++)
	{
		pthread_create(&chain->tuning_core_thread, NULL, core_tuning, chain);
	}

	applog(LOG_WARNING, "Starting auto voltage control");

    c = 0;
    uint32_t tuning_time_ms = 0;
	while(clover_voltage_running(&g_voltage_control))
	{
		cgsleep_ms(g_global_tuning.sample_time_ms);

		if (opt_clover_no_global_tuning || no_work)
			continue;

		float global_yield_sum = 0;
		float global_yield_count = 0;

		for (clover_chain_t **p = vc->chains; *p; p++)
		{
			clover_chain_t *chain = *p;

			if (!chain->enabled)
				continue;

			double sum = 0;
			int yield_count = 0;

			for (int i=0;i<chain->chip_count;i++)
			{
				clover_chip_t *chip = &chain->chips[i];

				//for sync snapshot
				clover_yield_item yield_table[COUNTOF(chip->yield_table)];
				int yield_table_tail;
				int yield_table_length;

				pthread_mutex_lock(&chip->yield_mutex);
				memcpy(yield_table, chip->yield_table, sizeof(yield_table));
				yield_table_tail = chip->yield_table_tail;
				yield_table_length = chip->yield_table_length;
				pthread_mutex_unlock(&chip->yield_mutex);

				chip->yield_short_term = yield_table_window(chip, yield_table, yield_table_tail, yield_table_length, opt_yield_sampling_window);
				chip->yield_long_term = yield_table_window(chip, yield_table, yield_table_tail, yield_table_length, opt_yield_sampling_window * 3);


				if (chip->yield_short_term >= 0)
				{
					sum += chip->yield_short_term;
					yield_count++;
				}

				if (!chip->yield_warned && chip->yield_long_term >= 0 && chip->yield_long_term < 0.2 && total_secs > 500)
				{
					applog(LOG_WARNING, "Chip %s.%d YIELD EXCEPTION, %.2f%%", chain->name, chip->id, chip->yield_long_term * 100);
					cgevent_add(LOG_WARNING, "Chip %s.%d YIELD EXCEPTION, %.2f%%", chain->name, chip->id, chip->yield_long_term * 100);
					chip->yield_warned = true;
				}
			}


			if (yield_count)
			{
				chain->tuning_diff1_yield = sum / yield_count;

				global_yield_count++;
				global_yield_sum += chain->tuning_diff1_yield;
			}
		}

		if (global_yield_count)
		{
			float watt = vc->output_voltage_mv / 1000.0 * vc->power_current;
			float bias = 0;
			float global_yield = global_yield_sum / global_yield_count;

			if (watt > opt_clover_power_limit_w)
			{
				float over_power = watt - opt_clover_power_limit_w;
				bias = 1.6E-9 * pow(over_power, 4);
				bias = fmin(bias, 0.5);
				applog(LOG_WARNING, "Over power control: %.2f, %.4f", over_power, bias);
			}

			g_global_pid.myInput = global_yield + bias;

			PID_Compute(&g_global_pid);

			vc->pid.mySetpoint = opt_clover_level_voltage_mv + g_global_pid.myOutput;

			if (c++ % 10 == 0)
				applog(LOG_WARNING, "global tuning : %.1f%% + %.1f%%, %.2f mV, %.2f mV, %.3f V, %.2f W", global_yield * 100, bias * 100, g_global_pid.myOutput, vc->pid.mySetpoint, vc->output_voltage_mv / 1000.0, vc->output_voltage_mv / 1000.0 * vc->power_current);
		}

		tuning_time_ms += g_global_tuning.sample_time_ms;
		if (tuning_time_ms > opt_clover_tuning_file_interval_ms)
		{
			applog(LOG_WARNING, "Writing tuning file %s", opt_clover_tuning_file);
			tuning_file_write();
			tuning_time_ms = 0;
		}
	}
	return NULL;
}

static void *core_tuning(void *v)
{
	clover_chain_t *chain = v;
	clover_chip_t *chips[1000];

	RenameThreadF("core_tn_%s", chain->name);

	while(chain->enabled)
	{
		cgsleep_ms(opt_clover_core_tuning_interval_ms);

		if (no_work)
			continue;

		chain->spi_errors = fmax(chain->spi_errors - opt_clover_core_tuning_interval_ms / 1000.0 * opt_clover_max_spi_error_rate_ps, 0);

		int max_row = -1;
		int max_col = -1;
		int min_row = -1;
		int min_col = -1;
		for (int row=0;row<chain->voltage_levels;row++)
		{
			//level bias
			float avg = 0;
			for (int col=0;col<chain->level_chips;col++)
			{
				int i = row * chain->level_chips + col;
				avg += chain->chips[i].yield_long_term;
			}

			avg /= chain->level_chips;

			if (avg >= 0)
			{
				PidType *pid = &chain->level_bias_pid[row];
				pid->myInput = avg;
				PID_Compute(pid);
				chain->level_bias[row] = pid->myOutput;
			}

			//get max voltage row and most yield chip

			if (max_row == -1 || (chain->level_voltages[row] + chain->level_bias[row] > chain->level_voltages[max_row] + chain->level_bias[max_row]))
			{
				for (int col=0;col<chain->level_chips;col++)
				{
					clover_chip_t *chip = &chain->chips[row * chain->level_chips + col];
					if (chip->yield_long_term == -1)
						continue;
					if (chip->device_freq + opt_clover_core_tuning_freq_step >= opt_clover_device_freq * (1 + opt_clover_freq_bias_rate))
						continue;	//cannot increase frequency any more

					if (max_col == -1 || (chip->yield_long_term > chain->chips[row * chain->level_chips + max_col].yield_long_term))
					{
						max_row = row;
						max_col = col;
					}
				}
			}

			//get min voltage row and chip
			if (min_row == -1 || (chain->level_voltages[row] + chain->level_bias[row] < chain->level_voltages[min_row] + chain->level_bias[min_row]))
			{
				for (int col=0;col<chain->level_chips;col++)
				{
					clover_chip_t *chip = &chain->chips[row * chain->level_chips + col];
					if (chip->yield_long_term == -1)
						continue;
					if (chip->device_freq - opt_clover_core_tuning_freq_step <= opt_clover_device_freq * (1 - opt_clover_freq_bias_rate))
						continue;	//cannot decrease frequency any more
					if (min_col == -1 || (chip->yield_long_term < chain->chips[row * chain->level_chips + min_col].yield_long_term))
					{
						min_row = row;
						min_col = col;
					}
				}
			}
		}

		if (max_row != -1)
		{
			clover_chip_t *chip = &chain->chips[max_row * chain->level_chips + max_col];

			int newpll = 1 - chip->pll;
			int newfreq = chip->device_freq + 3;
			if (clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) &&
				clover_switch_pll(chain->spi_fd, chip->id, newpll))
			{
				chip->pll = newpll;
				chip->device_freq = newfreq;
			}

			//back
			newpll = 1 - chip->pll;
			if (clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) &&
				clover_switch_pll(chain->spi_fd, chip->id, newpll))
			{
				chip->pll = newpll;
				chip->device_freq = newfreq;
			}
		}
		if (min_row != -1)
		{
			clover_chip_t *chip = &chain->chips[min_row * chain->level_chips + min_col];

			int newpll = 1 - chip->pll;
			int newfreq = chip->device_freq - 3;
			if (clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) &&
				clover_switch_pll(chain->spi_fd, chip->id, newpll))
			{
				chip->pll = newpll;
				chip->device_freq = newfreq;

				//back
				newpll = 1 - chip->pll;
				if (clover_set_pll_n(chain->spi_fd, chip->id, newpll, newfreq) &&
					clover_switch_pll(chain->spi_fd, chip->id, newpll))
				{
					chip->pll = newpll;
					chip->device_freq = newfreq;
				}
			}
		}
	}
	return NULL;
}

static void *status_report(void *argv)
{
	volatile clover_chain_t *chain = argv;

	RenameThreadF("status_rpt_%s", chain->name);

	bool first = true;

	while (chain->enabled)
	{
		//chip map
		FILE *fp;
		char buf[1000];
		sprintf(buf, "%s-%s-map", opt_clover_status, chain->name);
		fp = fopen(buf, "w");
		if (!fp)
		{
			applog(LOG_ERR, "open file %s failed:%s", buf, strerror(errno));
		}
		else
		{
			double sum_hashpower = 0;
			for (int row=0;row<chain->voltage_levels;row++)
			{
				clover_chip_t *r = chain->chips + row * chain->level_chips;
				//TODO use iteration to respect chain->level_chips
				fprintf(fp, "%d\t%.1f\t%.1f\t%5.2f\t%d\t%d\t", row,
						chain->level_voltages[row] * 1000,
						(r[0].temp + r[1].temp + r[2].temp)/3,
						chain->level_bias[row] * 1000,
						(r[0].yield_nonces + r[1].yield_nonces + r[2].yield_nonces),
						r[0].disabled_core_count + r[1].disabled_core_count + r[2].disabled_core_count);
				for (int col=0;col<chain->level_chips;col++)
				{
					clover_chip_t *chip = r + col;
					float core_rate = (float)g_effective_cores / CLOVER_CORES_PER_CHIP;
					float hashpower = chip->device_freq * 1000000.0 * CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR * core_rate;
					fprintf(fp, "R%-2dT%-2dE%-2d  %3.0f  %3.1f  %3d  %3d  %3d  %3d  %6.2f%%  %6.2f%%|\t",
							chip->rxfifo,
							chip->txfifo,
							chip->spi_error,
							chip->voltage * 1000,
							chip->temp,
							chip->temp_offset,
							chip->device_freq,
							chip->yield_nonces,
							chip->disabled_core_count,
							chip->yield_short_term * 100,
							chip->yield_long_term * 100
							);
					sum_hashpower += hashpower;
				}
				fprintf(fp, "\n");
			}

			fprintf(fp, "Hashpower:%.0f MHz\tWU:%.2f\tSPI Errors:%.2f\tyield:%.2lf%%\t%.3f V\t%.0f W\tTemp %.2f C, %.2f C\n",
					sum_hashpower / 1000000.0,
					sum_hashpower / 0xffffffffu / opt_clover_device_diff * 60,
					chain->spi_errors,
					chain->tuning_diff1_yield * 100 ,
					g_voltage_control.output_voltage_mv / 1000.0,
					g_voltage_control.output_voltage_mv / 1000.0 * g_voltage_control.power_current,
					chain->avg_temp, chain->board_temp
					);
			fprintf(fp, "\n");

			fclose(fp);
		}

		//tunning
		if (opt_global_tuning_tracking)
		{
			sprintf(buf, "%s-%s-tuning.csv", opt_clover_status, chain->name);
			if (first)
				fp = fopen(buf, "w");
			else
				fp = fopen(buf, "a");
			if (!fp)
			{
				applog(LOG_ERR, "open file %s failed:%s", buf, strerror(errno));
			}
			else
			{
				if (chain->tuning_diff1_yield > 0)
					fprintf(fp, "%.1f, %.3f, %.1f, %.0f\n",
							chain->tuning_diff1_yield * 100,
							g_voltage_control.output_voltage_mv / 1000.0,
							g_voltage_control.power_current,
							g_voltage_control.output_voltage_mv / 1000.0 * g_voltage_control.power_current);

				fclose(fp);
			}
		}

		first = false;
		cgsleep_ms(1000);
	}
	return NULL;
}

static void *global_monitor(void *v)
{
	int fan_error = 0;
	RenameThread("g_mon");
	cgsleep_ms(3000);
	while (42)
	{
		for (int i=0;i<COUNTOF(cooling_fans);i++)
		{
			clover_fan_control_t *fan = &cooling_fans[i];
			if (clover_fan_speed_is_low(fan))
			{
				fan_error++;

				if (fan_error > 1)
				{
					int retry = 4;
					applog(LOG_ERR, "fan failure, exiting");
		            cgevent_add(LOG_ERR, "shutdown due to fan-%d.%d error", fan->pwm_chip, fan->pwm_id);
					light_error_led();
					clover_fan_disable_chains(fan);
					while (clover_voltage_running(&g_voltage_control)) {
						cgsleep_ms(600);
						if (--retry <= 0)
							break;
					}
					if ((retry <= 0) && !fan->exit) {
						clover_fan_shutdown(fan);
					}
					kill_work();

					break;
				}
			}
			else
			{
				fan_error = 0;
			}
		}
		for (clover_chain_t *chain = c12_chains; chain->name; chain++) {
			if (!chain->enabled)
				continue;

			if (!clover_read_board_temp(chain, &chain->board_temp))
				continue;

			if ((opt_clover_board_temp_max > 0) && (chain->board_temp > opt_clover_board_temp_max)) {
				applog(LOG_ERR, "board %s overheating, temp %.1f, disabling", chain->name, chain->board_temp);
				cgevent_add(LOG_ERR, "Board %s overheated and disabled, temp %.1f", chain->name, chain->board_temp);
				chain->enabled = false;
				light_error_led();
			}
		}
		cgsleep_ms(500);
	}
	return NULL;
}

bool setup_chip(clover_chain_t *chain, clover_chip_t *chip, bool bypass_pll24m, uint8_t *temp_offset_data)
{
	if (chip->id == 1 || chip->id == chain->chip_count || chip->id % 20 == 0)
		applog(LOG_WARNING, "setting up chip %s", chip->name);
	if (!clover_set_testmode(chain->spi_fd, chip->id, false))
	{
		applog(LOG_WARNING, "chip %s set testmode failed, ignored", chip->name);
		return false;
	}

	if (bypass_pll24m && !clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_PLL24M, 0x80000000))
	{
		applog(LOG_WARNING, "chip %s bypass pll24m failed, ignored", chip->name);
		return false;
	}

	if (!clover_set_pll_n(chain->spi_fd, chip->id, 1, opt_clover_staging_freq))
	{
		applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
		return false;
	}
	if (!clover_set_pll_n(chain->spi_fd, chip->id, 0, opt_clover_staging_freq))
	{
		applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
		return false;
	}
	if (!clover_switch_pll(chain->spi_fd, chip->id, 0))
	{
		applog(LOG_WARNING, "chip %s switch pll failed, ignored", chip->name);
		return false;
	}
	if (!clover_pll_output(chain->spi_fd, chip->id, true))
	{
		applog(LOG_WARNING, "chip %s set pll output failed, ignored", chip->name);
		return false;
	}

	chip->device_freq = opt_clover_staging_freq;

	if (!clover_set_difficulty(chain->spi_fd, chip->id, chip->device_diff))
	{
		applog(LOG_WARNING, "chip %s set difficulty failed, ignored", chip->name);
		return false;
	}
	if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_NTIME, opt_clover_ntime_offset))
	{
		applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
		return false;
	}

	if (!clover_enable_sensors(chain->spi_fd, chip->id, CLOVER_SENSORS_TEMP|CLOVER_SENSORS_VOLTAGE, true))
	{
		applog(LOG_WARNING, "chip %s enable sensors failed, ignored", chip->name);
		return false;
	}

	if (!clover_set_adc_channel(chain->spi_fd, chip->id, 1))
	{
		applog(LOG_WARNING, "chip %s set adc failed, ignored", chip->name);
		return false;
	}

	if (!clover_soft_reset(chain->spi_fd, chip->id))
	{
		applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
		return false;
	}

	cgsleep_ms(1);

	if (!opt_clover_update_eeprom && chain->eeprom_addr)
	{
		chip->temp_offset = (int)*temp_offset_data + 200;
	}
	else
	{
		float temp;
		if (!clover_get_temp(chain->spi_fd, chip->id, &temp, chain->board_temp, 4))
		{
			applog(LOG_WARNING, "calibration of temp sensor failed, use defaut value %d", CLOVER10_DEFAULT_TEMP_OFFSET);
			chip->temp_offset = CLOVER10_DEFAULT_TEMP_OFFSET;
		}
		else
		{
			chip->temp_offset = temp;
		}
		*temp_offset_data = chip->temp_offset - 200;
	}

	chip->enabled = true;

	return true;
}

static bool bringup_chain(clover_chain_t *chain, int target_voltage_mv, bool bypass_pll24m)
{
	if (!chain->enabled)
		return true;

	for (int retry = 1; retry < 10; retry++)
	{
		applog(LOG_WARNING, "bringup chain %s, attempt %d", chain->name, retry);

		for (int c=0; c<chain->chip_count;c++)
		{
			chain->chips[c].voltage = 0;
			chain->chips[c].core_mask = 0;
			chain->chips[c].disabled_core_count = CLOVER_CORES_PER_CHIP;
			chain->chips[c].enabled = false;
		}

		if (!gpio_set(chain->gpio_reset, true))
		{
			applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
			return false;
		}
		cgsleep_ms(10);
		if (!gpio_set(chain->gpio_reset, false))
		{
			applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
			return false;
		}
		cgsleep_ms(10);

		bool has_failed = false;
		for (int c=0; c<chain->chip_count && !has_failed;c++)
		{

			clover_chip_t *chip = &chain->chips[c];

			//keep alive
			g_power->get_voltage(g_power);

			bool voltage_modified;
			int iteration = 0;
			do
			{
				voltage_modified = false;
				for (int i=0;i<c;i++)
				{
					clover_chip_t *check_chip = &chain->chips[i];

					for (int j=0;j<CLOVER_CORES_PER_CHIP && (check_chip->core_mask >> (CLOVER_CORES_PER_CHIP - 1) == 0);j++)
					{
						if (!clover_get_voltage(chain->spi_fd, check_chip->id, &check_chip->voltage, 2))
							return false;

						if (check_chip->voltage * 1000 <= target_voltage_mv)
							break;

						check_chip->core_mask <<= 1;
						check_chip->core_mask |= 1;

						clover_set_coremask(chain->spi_fd, check_chip->id, check_chip->core_mask & opt_clks);

						check_chip->disabled_core_count--;

						applog(LOG_INFO, "chip %s voltage %.4f over %.4f, open core to lower the voltage", check_chip->name, check_chip->voltage, target_voltage_mv / 1000.0);

						voltage_modified = true;
					}
				}
				if (voltage_modified)
					applog(LOG_INFO, "voltage modified, chip %s, iteration %d", chip->name, ++iteration);
			} while(voltage_modified);

			if (!setup_chip(chain, chip, true, &chain->eeprom.body.temp_offsets[c]))
				has_failed = true;
		}
		if (!has_failed)
			return true;

		//for retrying
		for (int row=0;row<chain->voltage_levels;row++)
		{
			char line[200] = {0};
			for (int col=0;col<chain->level_chips;col++)
			{
				clover_chip_t *chip = &chain->chips[row * chain->level_chips + col];
				char buf[200] = {0};
				sprintf(buf, "%.0f  ", chip->voltage * 1000);
				strcat(line, buf);
			}
			applog(LOG_ERR, "%d: %s", row, line);
		}
		applog(LOG_WARNING, "bring up chain %s failed, retrying %d", chain->name, retry);
		cgsleep_ms(500);
	}
	applog(LOG_ERR, "chain %s bring up failed", chain->name);
	return false;
}

static void c12_detect(bool hotplug)
{
	if (hotplug)
		return;

	crcInit();
	clover_driver_init(0);
	crlog = _log;

	v33_reset();

	uint32_t clk0 = strtoul(opt_clover_clk0, NULL, 0);
	uint32_t clk1 = strtoul(opt_clover_clk1, NULL, 0);
	opt_clks = (uint64_t)clk1 << 32 | clk0;

	switch (opt_clover_chip_class)
	{
	case 0: break;
	case 1:	opt_clks &= 0x1FFFFFFFFDFFFF; break;
	case 2:	opt_clks &= 0x1FFFFFFFF9FFFF; break;
	case 3:	opt_clks &= 0x1FFFFFFFF9FFFC; break;
	case 4:	opt_clks &= 0x1FFFF8FFF9FFFC; break;
	default:
		applog(LOG_ERR, "invalid chip class %d", opt_clover_chip_class);
		return;
	}

	if (opt_clover_chip_class)
	{
		g_global_tuning.min -= 20;
	}

	for (int i=0;i<CLOVER_CORES_PER_CHIP;i++)
	{
		if ((opt_clks >> i) & 1)
		{
			g_effective_cores++;
		}
	}

	setup_pid(&g_global_pid, &g_global_tuning);
    g_global_pid.mySetpoint = opt_clover_tuning_factor;

	applog(LOG_ERR, "%d effective cores, use global factor %.4f", g_effective_cores, opt_clover_tuning_factor);

	g_power = power_init_g1303(opt_power_i2c_bus);
	if (!g_power || !g_power->enable(g_power, false))
	{
		applog(LOG_ERR, "power init failed:%s", strerror(errno));
		return;
	}

	for (clover_chain_t *chain = c12_chains; chain->name; chain++)
	{
		clover_led_set(chain->led, "trigger", "none");

        for (int j=0;j<COUNTOF(chain->level_bias_pid);j++)
        {
        	PidType *pid = &chain->level_bias_pid[j];
        	setup_pid(pid, &g_level_bias);
        	pid->mySetpoint = opt_clover_tuning_factor;
        }
    }

	//init fan control
    if (!clover_fan_init(cooling_fans, COUNTOF(cooling_fans)))
		goto fatal;

    applog(LOG_WARNING, "wait for fans spinning up");
    cgsleep_ms(1200);
	for (int i=0;i<COUNTOF(cooling_fans);i++)
	{
		if (clover_fan_speed_is_low(&cooling_fans[i]))
		{
			applog(LOG_ERR, "fan speed is low, shutting down:%d", i);
			cgevent_add(LOG_ERR, "miner disabled due to fan-%d.%d error", cooling_fans[i].pwm_chip, cooling_fans[i].pwm_id);
			goto fatal;
		}
	}

	// setup chains, enabled chain at the end
	if (!clover_setup_chains(c12_chains))
		goto fatal;

	if (!clover_wait_for_cooling(c12_chains, opt_clover_board_temp_min))
		goto fatal;

	// start initializing, disable chain on error
	int boot_voltage_mv = MIN((opt_clover_level_voltage_start_mv - 10) * opt_clover_voltage_levels, g_voltage_control.max_voltage_mv);
	int power_cycle_limit = 50;

	applog(LOG_WARNING, "Brining up chains with voltage %d mV", boot_voltage_mv);

	int power_cycle;
	for (power_cycle = 1;power_cycle <= power_cycle_limit; power_cycle++)
	{
		clover_chain_t *first_chain = c12_chains;

		if (!gpio_set(first_chain->gpio_reset, true))
		{
			applog(LOG_ERR, "assert reset failed");
			goto fatal;
		}

		if (!g_power->enable(g_power, false))
		{
			applog(LOG_ERR, "power down failed :%s", strerror(errno));
			goto fatal;
		}

		cgsleep_ms(100);

		if (!g_power->set_voltage(g_power, boot_voltage_mv) ||
			!g_power->set_timeout(g_power, 180) ||
			!g_power->enable(g_power, true))
		{
			applog(LOG_ERR, "power up to %d mV failed :%s", boot_voltage_mv, strerror(errno));
			goto fatal;
		}

		cgsleep_ms(800);

		if (!gpio_set(first_chain->gpio_reset, false))
		{
			applog(LOG_ERR, "assert reset failed");
			goto fatal;
		}

		uint32_t n;
		if (clover_read_register(first_chain->spi_fd, 1, CLOVER_REG_SYSTEM, &n))
		{
			applog(LOG_WARNING, "power up successful, brining up chains");

			cgsleep_ms(3000);

			bool has_failed = false;
			for (clover_chain_t *chain = c12_chains; chain->name && !has_failed; chain++)
			{
				if (!chain->enabled)
					continue;

				if (!bringup_chain(chain, opt_clover_level_voltage_start_mv, true))
				{
					has_failed = true;
					if (!g_power->enable(g_power, false))
					{
						applog(LOG_ERR, "power off failed");
						goto fatal;
					}
					int retry_interval_s = 5;
					applog(LOG_ERR, "bringup chains failed, retrying in %d seconds", retry_interval_s);
					cgsleep_ms(retry_interval_s * 1000);
					break;
				}

				if (chain->eeprom_addr && opt_clover_update_eeprom)
				{
					char filename[256];
					sprintf(filename, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);

					if (!clover_eeprom_write(filename, &chain->eeprom))
					{
						applog(LOG_ERR, "eeprom write failed for chain %s", chain->name);
						goto fatal;
					}
				}
			}

			if (!has_failed)
				break;
		}

		applog(LOG_WARNING, "power up retrying : %d", power_cycle);
	}

	if (power_cycle > power_cycle_limit)
		goto fatal;

	//start auto fan control
	for (int i = 0; i < COUNTOF(cooling_fans); i++)
	{
		clover_fan_control_t *fan = &cooling_fans[i];
		PID_SetMode(&fan->pid, PID_Mode_Automatic);
	}

	tuning_file_t tuning = {0};
	bool tuning_valid = tuning_file_read(&tuning, c12_chains);

	//restore pid
	if (tuning_valid)
	{
		g_global_pid.myInput = tuning.global_input;
		g_global_pid.myOutput = tuning.global_output;
	}
	else
	{
		tuning.global_input = opt_clover_tuning_factor;
	}
	PID_SetMode(&g_global_pid, PID_Mode_Automatic);

	int i=0;
	for (clover_chain_t *chain = c12_chains; chain->name && i < COUNTOF(tuning.chain_data); chain++, i++)
	{
		if (chain->enabled)
		{
			//create cgpu for the chip
			struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
			cgpu->drv = &clover10_drv;
			cgpu->name = chain->name;
			cgpu->threads = 1;
			cgpu->device_data = chain;
			add_cgpu(cgpu);

			clover_led_set(chain->led, "trigger", "default-on");

			for (int j=0;j<COUNTOF(chain->level_bias_pid); j++)
			{
				if (tuning_valid)
				{
					chain->level_bias_pid[j].myInput = tuning.chain_data[i].level_bias_input[j];
					chain->level_bias_pid[j].myOutput = tuning.chain_data[i].level_bias_output[j];
					chain->level_bias[j] = tuning.chain_data[i].level_bias_output[j];
				}
				else
				{
					chain->level_bias_pid[j].myInput = opt_clover_tuning_factor;
				}
				PID_SetMode(&chain->level_bias_pid[j], PID_Mode_Automatic);
			}

			if (tuning_valid)
			{
				for (int j=0;j<chain->chip_count;j++)
				{
					chain->chips[j].tuning_freq_bias = tuning.chain_data[i].chip_freq_bias[j];
				}
			}
		}
		else
		{
			light_error_led();
		}
	}

	cgsleep_ms(100);

	g_voltage_control.power = g_power;
	g_voltage_control.boot_output_mv = boot_voltage_mv;
	g_voltage_control.boot_setpoint_mv = (float)boot_voltage_mv / opt_clover_voltage_levels;
	pthread_create(&g_voltage_thread, NULL, clover_voltage_control, &g_voltage_control);


	static pthread_t led_thread, monitor_thread, tuning_thread;
	pthread_create(&led_thread, NULL, running_led_control, NULL);
	pthread_create(&monitor_thread, NULL, global_monitor, NULL);
	pthread_create(&tuning_thread, NULL, global_tuning, &g_voltage_control);

	return;

	fatal:
	applog(LOG_ERR, "fatal error during initial procedure, exiting");
	if (g_power)
	{
		g_power->enable(g_power, false);
		g_power = NULL;
	}
	for (int i=0;i<COUNTOF(cooling_fans);i++)
	{
		clover_fan_shutdown(&cooling_fans[i]);
	}
	return;
}

bool c12_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;

	clover_voltage_control_incref(&g_voltage_control);

	if (opt_clover_status)
	{
		if (pthread_create(&chain->status_thread, NULL, status_report, chain))
		{
			applog(LOG_ERR, "failed to init status report thread:%s", strerror(errno));
		}
	}

	chain->preheating = true;

	cgtime(&chain->init_time);
	return true;
}

static int64_t c12_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;
	static uint8_t subid_table[] = {0, 2, 4, 8};
	static bool f = false;
	int64_t hashes = 0;
	applog(LOG_INFO, "Clover12 %s running scanwork", chain->name);

	uint8_t i;

	if (cgpu->shutdown)
		return 0;

	if (chain->spi_errors > opt_clover_spi_error_threshold)
	{
		applog(LOG_ERR, "chain %s failed too much (%.0f), disabling.", chain->name, chain->spi_errors);
		chain->enabled = false;
		light_error_led();
	}

	if (!chain->enabled)
		return -1;

	uint8_t j;
	float sum_temp = 0;
	float max_temp = -999;
	float min_temp = 999;
	for (j=0; j<chain->chip_count; j++)
	{
		//long loop, so check shutdown flag
		if (cgpu->shutdown)
			return 0;

		int32_t nonces = 0;
		clover_chip_t *chip = &chain->chips[j];

		if (!chip->enabled)
			continue;

		if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 1))
		{
			applog(LOG_WARNING, "[%s.%s] get voltage failed, ignored",chain->name, chip->name);
			chip->voltage = 0;
			chip->spi_error++;
			chain->spi_errors += 1;
		}

		int temp_raw;
		if (!clover_update_fifo_status2(chain->spi_fd, chip->id, &chip->rxfifo, &chip->txfifo, &temp_raw))
		{
			applog(LOG_ERR, "update status for chip %s failed", chip->name);
			chip->temp = 0;
			chip->spi_error++;
			chain->spi_errors += 1;
			continue;
		}
		chip->temp = temp_raw - chip->temp_offset;
		sum_temp += chip->temp;
		max_temp = MAX(chip->temp, max_temp);
		min_temp = MIN(chip->temp, min_temp);

		for (i=0; i<chip->txfifo; i++)
		{
			clover_proto_result_t result;
			if (!clover_read_nonce(chain->spi_fd, chip->id, &result))
			{
				applog(LOG_ERR, "read nonce from chip %s failed", chip->name);
				chip->spi_error++;
				chain->spi_errors += 1;
				continue;
			}

			if (cgpu->last_nonce == result.nonce)
			{
				if (!chain->preheating)
				{
					inc_hw_errors(thr);
					applog(LOG_DEBUG, "nonce duplicated[%08x]", result.nonce);
				}
				continue;
			}
			if (result.jobid >= CLOVER10_PENDING_WORKS)
			{
				if (!chain->preheating)
				{
					inc_hw_errors(thr);
					applog(LOG_DEBUG, "jobid invalid [%08x]", result.jobid);
				}
				continue;
			}
			if (result.subid >= CLOVER10_VMASK_NUM)
			{
				if (!chain->preheating)
				{
					inc_hw_errors(thr);
					applog(LOG_DEBUG, "subid invalid [%08x]", result.subid);
				}
				continue;
			}

			int j;
			struct work *work = chip->works[result.jobid];
			if (!work)
				continue;
			work->micro_job_id = subid_table[result.subid];
			memcpy(work->data, &(work->pool->vmask_001[work->micro_job_id]), 4);
			set_work_ntime(work, result.ntime);
			uint8_t core_id = (result.nonce >> 26) * CLOVER_MULTI_CORE_FACTOR + result.subid;
			if (core_id >= CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR)
			{
				inc_hw_errors(thr);
				applog(LOG_DEBUG, "invalid nonce of core id %d from chip %s.%s, nonce:%08x", core_id, chain->name, chip->name, result.nonce);
			}
			else if (!test_nonce_diff(work, result.nonce, chip->device_diff))
			{
				inc_hw_errors(thr);
				applog(LOG_DEBUG, "low diff nonce received from chip %s", chip->name);
			}
			else if (!submit_nonce(thr, work, result.nonce))
			{
				inc_hw_errors(thr);
				applog(LOG_DEBUG, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
				chip->name,
				result.jobid,
				result.subid,
				result.nonce,
				result.ntime);
				chip->core_status[core_id] = 'X';
			}
			else
			{
				applog(LOG_INFO, "Submitted result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.jobid, result.subid, result.nonce, result.ntime, (int)share_diff(work), work->job_id);
				nonces++;

				chip->core_status[core_id] = '*';
				chip->core_results[core_id] ++;
				chip->yield_nonces++;

				chip->yield_diff1_nonces += chip->device_diff;
			}
		}
		hashes += ((int64_t)nonces << 32) * chip->device_diff;
	}

	chain->avg_temp = sum_temp / chain->chip_count;
	chain->min_temp = min_temp;
	chain->max_temp = max_temp;

	if ((opt_clover_chip_temp_max > 0) && (chain->avg_temp > opt_clover_chip_temp_max)) {
		applog(LOG_ERR, "chain %s overheating, temp %.1f, disabling", chain->name, chain->avg_temp);
		cgevent_add(LOG_ERR, "Chain %s overheated and disabled, temp %.1f", chain->name, chain->avg_temp);
		chain->enabled = false;
		light_error_led();
		return -1;
	}

	if (hashes)
		shot_running_led = true;

	cgsleep_ms(10);

	if (opt_clover_wl_boost > 0) {
		return hashes * opt_clover_wl_boost / 100;
	}

	return hashes;
}

static void clover10_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;

	tailsprintf(buf, len, "%s %d D%d %dM %.1fC %.1f %.0f %.1f%%",
		chain->name,
		chain->chip_count,
		opt_clover_device_diff,
		opt_clover_device_freq,
		chain->avg_temp,
		chain->avg_voltage_mv,
		g_voltage_control.pid.myOutput,
		cooling_fans[0].pid.myOutput
		);
}

static void c12_thread_shutdown(struct thr_info *thr)
{
    if ((thr != NULL) && (thr->cgpu != NULL)) {
    	clover_chain_t *chain = thr->cgpu->device_data;
    	chain->enabled = false;
    	//pthread_mutex_lock(&chain->voltage_running_mutex);
        applog(LOG_WARNING, "chain %s: power down", chain->name);
        //delay for the threads
        cgsleep_ms(600);
//        if (chain->status_thread)
//        	pthread_join(chain->status_thread, NULL);
//        if (chain->tuning_core_thread)
//        	pthread_join(chain->tuning_core_thread, NULL);
		gpio_set(chain->gpio_reset, true);
		if (clover_voltage_control_decref(&g_voltage_control) == 0)
		{
			if (g_power->enable(g_power, false))
				applog(LOG_WARNING, "Main power down");
			for (int i=0;i<COUNTOF(cooling_fans);i++)
			{
				clover_fan_shutdown(&cooling_fans[i]);
			}
		}
		clover_led_set(chain->led, "trigger", "heartbeat");
    }
}

static struct api_data *clover_api_stats(struct cgpu_info *cgpu)
{
    struct api_data *root = NULL;
    clover_chain_t *chain = (clover_chain_t *)cgpu->device_data;
    char *enabled;
	char buffer[16];

    if (chain->enabled)
        enabled = "Y";
    else
        enabled = "N";

    root = api_add_string(root, "Chain Enabled", enabled, true);
    root = api_add_int(root, "Chip Count", &chain->chip_count, false);
    root = api_add_int(root, "Device Diff", &opt_clover_device_diff, false);
    root = api_add_int(root, "Device Freq", &opt_clover_device_freq, false);
    root = api_add_temp(root, "Temp Avg", &chain->avg_temp, false);
    root = api_add_volts(root, "Voltage Avg", &chain->avg_voltage_mv, false);
    root = api_add_volts(root, "Voltage", &g_voltage_control.output_voltage_mv, true);

    clover_fan_control_t *fan = &cooling_fans[0];
    root = api_add_temp(root, "Fan Duty", &fan->pid.myOutput, true);

	for (int i = 0; i < fan->fan_count; i++)
	{
		snprintf(buffer, sizeof(buffer), "Fan%d Speed", i);
		root = api_add_int(root, buffer, &fan->fan_speed[i], true);
	}

    return root;
}

static inline void level_name(char *buf, const char *name, int row)
{
    sprintf(buf, "L%d %s", row, name);
}

static inline void chip_name(char *buf, const char *name, int row, int col)
{
    sprintf(buf, "C%d.%d %s", row, col, name);
}

static struct api_data *clover_api_debug(struct cgpu_info *cgpu)
{
    double sum_hashpower;
    float core_rate, hashpower;
    int row, col;
    clover_chip_t *r, *chip;
    char name[64];
    int nval;
    float fval;
    double dval;
    struct api_data *root = NULL;
    clover_chain_t *chain = (clover_chain_t *)cgpu->device_data;

    root = clover_api_stats(cgpu);

    if (!chain->enabled)
        return root;

    sum_hashpower = 0;
    for (row = 0; row < chain->voltage_levels; row++) {
        r = chain->chips + row * chain->level_chips;

        level_name(name, "Voltage", row);
        nval = chain->level_voltages[row] * 1000;
        root = api_add_int(root, name, &nval, true);

        level_name(name, "Temp Avg", row);
        fval = (r[0].temp + r[1].temp + r[2].temp) / 3;
        root = api_add_temp(root, name, &fval, true);

        level_name(name, "Bias", row);
        fval = chain->level_bias[row] * 1000;
        root = api_add_temp(root, name, &fval, true);

        level_name(name, "Yield", row);
        nval = r[0].yield_nonces + r[1].yield_nonces + r[2].yield_nonces;
        root = api_add_int(root, name, &nval, true);

        level_name(name, "Cores", row);
        nval = r[0].disabled_core_count + r[1].disabled_core_count + r[2].disabled_core_count;
        root = api_add_int(root, name, &nval, true);

        for (col = 0; col < chain->level_chips; col++) {
            chip = r + col;
            core_rate = (float)g_effective_cores / CLOVER_CORES_PER_CHIP;
            hashpower = chip->device_freq * 1000000.0 * CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR * core_rate;

            sum_hashpower += hashpower;

            chip_name(name, "Rxfifo", row, col);
            nval = chip->rxfifo;
            root = api_add_int(root, name, &nval, true);

            chip_name(name, "Txfifo", row, col);
            nval = chip->txfifo;
            root = api_add_int(root, name, &nval, true);

            chip_name(name, "Voltage", row, col);
            fval = chip->voltage * 1000;
            root = api_add_volts(root, name, &fval, true);

            chip_name(name, "Temp", row, col);
            root = api_add_temp(root, name, &chip->temp, true);

            chip_name(name, "Temp Offset", row, col);
            root = api_add_int(root, name, &chip->temp_offset, true);

            chip_name(name, "Freq", row, col);
            root = api_add_int(root, name, &chip->device_freq, true);

            chip_name(name, "Yield", row, col);
            root = api_add_int(root, name, &chip->yield_nonces, true);

            chip_name(name, "Disabled Cores", row, col);
            root = api_add_int(root, name, &chip->disabled_core_count, true);

            chip_name(name, "Yield Short", row, col);
            dval = chip->yield_short_term * 100;
            root = api_add_double(root, name, &dval, true);

            chip_name(name, "Yield Long", row, col);
            dval = chip->yield_long_term * 100;
            root = api_add_double(root, name, &dval, true);
        }
    }

    dval = sum_hashpower / 1000000.0;
    root = api_add_double(root, "Hashpower", &dval, true);

    dval = sum_hashpower / 0xffffffffu / opt_clover_device_diff * 60;
    root = api_add_double(root, "WU", &dval, true);

    dval = chain->tuning_diff1_yield * 100;
    root = api_add_double(root, "Yield", &dval, true);
	/*
    fval = g_voltage_control.output_voltage_mv / 1000.0;
    root = api_add_volts(root, "Voltage", &fval, true);
	*/
    root = api_add_volts(root, "Power Current", &g_voltage_control.power_current, true);

    fval = g_voltage_control.output_voltage_mv / 1000.0 * g_voltage_control.power_current;
    root = api_add_volts(root, "Power Consumption", &fval, true);

    return root;
}

static struct api_data *clover_api_diagnostic(struct cgpu_info *cgpu)
{
    struct api_data *root = NULL;
    clover_chain_t *chain = (clover_chain_t *)cgpu->device_data;
    char *enabled;
	char buffer[64] = {0};

    if (chain->enabled)
        enabled = "Y";
    else
        enabled = "N";

	double dev_runtime = cgpu_runtime(cgpu);
	double mhs = cgpu->total_mhashes / dev_runtime;

	root = api_add_string(root, "Name", chain->name, true);

	memcpy(buffer, &chain->eeprom.header.serial, sizeof(clover_serial_t));
	root = api_add_string(root, "SN", buffer, true);

    root = api_add_string(root, "Enabled", enabled, true);
    root = api_add_int(root, "Chips", &chain->chip_count, false);
    root = api_add_int(root, "Freq", &opt_clover_device_freq, false);
    root = api_add_temp(root, "Temp", &chain->avg_temp, false);
    root = api_add_volts(root, "V", &chain->avg_voltage_mv, false);
	root = api_add_elapsed(root, "Elapsed", &(total_secs), true);
	root = api_add_mhs(root, "MHS5m", &cgpu->rolling5, false);
	root = api_add_mhs(root, "MHSav", &mhs, false);

    clover_fan_control_t *fan = &cooling_fans[0];
    root = api_add_temp(root, "Fan", &fan->pid.myOutput, true);

	for (int i = 0; i < fan->fan_count; i++)
	{
		snprintf(buffer, sizeof(buffer), "RPM%d", i);
		root = api_add_int(root, buffer, &fan->fan_speed[i], true);
	}

    return root;
}

struct device_drv clover10_drv = {
	.drv_id = DRIVER_c12,
	.dname = "C12",
	.name = "C12",
	.drv_detect = c12_detect,
	.thread_init = c12_thread_init,
	.hash_work = hash_queued_work,
	.scanwork = c12_scanwork,
	.queue_full = clover_queue_full,
	.flush_work = clover_flush_work,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
	.thread_shutdown = c12_thread_shutdown,
	.zero_stats = clover_zero_stats,
    .get_api_stats = clover_api_stats,
    .get_api_debug = clover_api_debug,
    .get_api_diagnostic = clover_api_diagnostic
};
