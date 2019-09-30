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

#include "driver-clover10.h"
#include "clover-driver.h"

int opt_clover_spi_speed = CLOVER10_SPI_DEFAULT_SPEED;
int opt_clover_chain_speed = CLOVER10_SPI_DEFAULT_SPEED;
bool  opt_clover_fake_pow = false;
int opt_clover_ntime_offset = 60;
int opt_clover_update_interval = 60;
int opt_clover_rx_fifo_length = 8;
int opt_clover_device_diff = 128;
int opt_clover_pool_interval_ms = 100;
int opt_clover_device_freq = 520;
float opt_clover_freq_bias = 0;		// greatest freq diff / target freq
bool opt_clover_dump_work = false;
int opt_clover_voltage_levels = 36;
int opt_clover_level_chips = 3;
int opt_clover_level_voltage_mv = 325;
int opt_clover_level_voltage_start_mv = 400;
int opt_clover_power_timeout_s = 30;
int opt_clover_core_powerup_delay_ms = 10;
bool opt_clover_dummy_power = false;
float opt_clover_fan_kp = 20;
float opt_clover_fan_ki = 1;
float opt_clover_fan_kd = 0.5;
int opt_clover_fan_min = 0;
float opt_clover_target_temp = 70;
int opt_clover_fan_control_interval_ms = 50;
int opt_clover_fan_speed_threshold = 100; /* rpm */
int opt_clover_fan_error_max_ms = 3000;
int opt_clover_fan_speed_sample_interval_ms = 1000;
char *opt_clover_status = NULL;
int opt_clover_voltage_sample_interval_ms = 200;
float opt_clover_voltage_p = 20;
float opt_clover_voltage_i = 5;
float opt_clover_voltage_d = 0.5;
bool opt_clover_update_eeprom = false;
float opt_clover_odd_level_adc_bias_mv = 3;
float opt_clover_even_level_adc_bias_mv = 1.2;
bool opt_clover_no_global_tuning = false;
unsigned int opt_clover_closing_core = 150;
float opt_clover_closing_voltage_bias = 0;
uint32_t opt_clover_device_mask = 0xffffffff;
float opt_clover_tuning_factor = 0.985;
int opt_clover_chain_retries = 4;
int opt_clover_chain_retry_interval_s = 3;
char *opt_clover_profile = NULL;
int opt_clover_spi_error_threshold = 100;
int opt_yield_sampling_interval_ms = 1000;
int opt_yield_sampling_window = 180;
int opt_chain_power_limit = 800;
extern bool no_work;

static pthread_t fan_speed_sample_thread;
static int fan_speed_sample_thread_quit = 0;
static int fan_speed_sample_thread_inited = 0;

int opt_core_tuning_interval_ms = 500;

bool shot_running_led = false;

#define LED_BASE_PATH "/sys/class/leds"
#define RUNNING_LED "/sys/class/leds/ctrl_led_green"
#define ERROR_LED "/sys/class/leds/ctrl_led_red"

static clover_fan_control_t clover10_fans[] = {
	//PL
	{.soft_pwm = false, .pwm_gpio = 0, .inversed_polarity=true, .fan_count = CLOVER10_FAN_PER_FANCTRL},
//	{.pwm_gpio = 352 + 0 * 32 + 10, .inversed_polarity=true, .fan_count = CLOVER10_FAN_PER_FANCTRL},
//	{.pwm_gpio = 352 + 0 * 32 + 11, .inversed_polarity=true, .fan_count = CLOVER10_FAN_PER_FANCTRL},
//	{.pwm_gpio = 352 + 0 * 32 + 12, .inversed_polarity=true, .fan_count = CLOVER10_FAN_PER_FANCTRL},
};

#define CLOVER10_FAN_TOTAL (COUNTOF(clover10_fans) * CLOVER10_FAN_PER_FANCTRL)

// hardware layout
#ifndef USE_CLOVER_FPGA
static clover_chain_t clover10_chains[] = {
									//PG?                       PE?
		{.name = "1",  .gpio_reset = 32 * 6 + 0, .gpio_plug = 32 * 4 + 1,		.spi_bus = 1,	.spi_cs = 0, .i2c_bus = 1, .power_channel = 0, .led = "hash_led0", .fan = &clover10_fans[0], .eeprom_addr = 0x50, .board_temp_addr = 0x48,},
		{.name = "2",  .gpio_reset = 32 * 6 + 1, .gpio_plug = 32 * 4 + 3,       .spi_bus = 1,	.spi_cs = 1, .i2c_bus = 1, .power_channel = 1, .led = "hash_led1", .fan = &clover10_fans[0], .eeprom_addr = 0x51, .board_temp_addr = 0x49,},
		{.name = "3",  .gpio_reset = 32 * 6 + 2, .gpio_plug = 32 * 4 + 5,		.spi_bus = 1,	.spi_cs = 2, .i2c_bus = 1, .power_channel = 2, .led = "hash_led2", .fan = &clover10_fans[0], .eeprom_addr = 0x52, .board_temp_addr = 0x4a,},
//		{.name = "4",  .gpio_reset = 32 * 6 + 3, .gpio_plug = 32 * 4 + 7,       .spi_bus = 1,	.spi_cs = 3, .i2c_bus = 2, .power_channel = 2, .led = "hash_led3", .fan = &clover10_fans[1], .eeprom_addr = 0x50, .board_temp_addr = 0x48,},
//		{.name = "5",  .gpio_reset = 32 * 6 + 4, .gpio_plug = 32 * 4 + 9,       .spi_bus = 1,	.spi_cs = 4, .i2c_bus = 2, .power_channel = 1, .led = "hash_led4", .fan = &clover10_fans[1], .eeprom_addr = 0x51, .board_temp_addr = 0x49,},
//		{.name = "6",  .gpio_reset = 32 * 6 + 5, .gpio_plug = 32 * 4 + 11,      .spi_bus = 1,	.spi_cs = 5, .i2c_bus = 2, .power_channel = 0, .led = "hash_led5", .fan = &clover10_fans[1], .eeprom_addr = 0x52, .board_temp_addr = 0x4a,},
//		{.name = "7",  .gpio_reset = 32 * 6 + 6, .gpio_plug = 32 * 4 + 15,      .spi_bus = 1,	.spi_cs = 6, .i2c_bus = 3, .power_channel = 2, .led = "hash_led6", .fan = &clover10_fans[2], .eeprom_addr = 0x50, .board_temp_addr = 0x48,},
//		{.name = "8",  .gpio_reset = 32 * 6 + 7, .gpio_plug = 32 * 4 + 17,      .spi_bus = 1,	.spi_cs = 7, .i2c_bus = 3, .power_channel = 1, .led = "hash_led7", .fan = &clover10_fans[2], .eeprom_addr = 0x51, .board_temp_addr = 0x49,},
//		{.name = "9",  .gpio_reset = 32 * 6 + 8, .gpio_plug = 32 * 0 + 3 + 352, .spi_bus = 1,	.spi_cs = 8, .i2c_bus = 3, .power_channel = 0, .led = "hash_led8", .fan = &clover10_fans[2], .eeprom_addr = 0x52, .board_temp_addr = 0x4a,},	//PL3
};

#else
clover_chain_t clover10_chains[] = {
		{.name = "0", .chip_count = 1, .gpio_reset = 32 * 6 + 0, .spi_cs = 3, .voltage_levels = 1, .level_voltage_mv = 350},
};
#endif

static void _log(int prio, const char *fmt, ...) {
	if (opt_debug || prio != LOG_DEBUG) {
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

static void dumpwork(struct work *work, uint32_t nonce, uint8_t subid)
{
	if (opt_clover_dump_work)
	{
		uint8_t data[44];
		memcpy(data, work->midstate, 32);
		memcpy(data + 32, work->data + 64, 12);

		char *send = bin2hex(data, sizeof(data));
		char *hash = bin2hex(work->hash, sizeof(work->hash));
		applog(LOG_WARNING, "WorkDump - subid[%d] data[%s] nonce[%08x](%d) hash[%s] diff[%d]", subid, send, nonce, nonce >> 26,  hash, (int)share_diff(work));
		free(hash);
		free(send);
	}
}

static void *running_led_control(void *v)
{
	echofile(ERROR_LED "/trigger", "none");

    echofile(RUNNING_LED "/trigger", "oneshot");
    echofile(RUNNING_LED "/invert", "1");

	while(42)
	{
		if (shot_running_led)
		{
			echofile(RUNNING_LED "/shot", "1");
			shot_running_led = false;
		}
		cgsleep_ms(2000);
	}
}

static inline void light_error_led()
{
	echofile(ERROR_LED "/trigger", "timer");
}

#define KILL_HASH_LED(_chain) hash_led(_chain, "none")
#define LIGHT_HASH_LED(_chain) hash_led(_chain, "default-on")
#define HEARTBEAT_HASH_LED(_chain) hash_led(_chain, "heartbeat")

static inline void hash_led(const clover_chain_t *chain, const char *trigger)
{
    char buf[256];
    snprintf(buf, sizeof(buf), "%s/%s/trigger", LED_BASE_PATH, chain->led);
    echofile(buf, trigger);
}

static bool fan_speed_is_low(clover_fan_control_t *fan)
{
	int i;

	for (i = 0; i < fan->fan_count; i++)
	{
		if (fan->fan_speed[i] < opt_clover_fan_speed_threshold)
		{
			return true;
		}
	}

	return false;
}

static void clover10_shutdown_chain(clover_chain_t *chain)
{
	if (chain != NULL)
	{
        applog(LOG_ERR, "chain %s: now to shutdown ..", chain->name);

		chain->enabled = false;
        cgsleep_ms(500);
		gpio_set(chain->gpio_reset, true);
		chain->power->enable(chain->power, false);

        HEARTBEAT_HASH_LED(chain);
    }
}

static void clover10_shutdown_chains_and_fanctrl(clover_fan_control_t *fan)
{
	clover_chain_t *chain;
	int i;

	light_error_led();

	for (i = 0; i < fan->chains_count; i++)
	{
		chain = fan->chains[i];

		if (chain->enabled)
		{
			clover10_shutdown_chain(chain);

            cgevent_add(LOG_ERR, "Chain %s shutdown due to fan-%d error", chain->name, fan->id);
		}
	}

	fan->chains_count = 0;

	fan->exit = true;

	applog(LOG_ERR, "Now to shutdown fanctrl-%d ..\n", fan->id);
}

static void *fan_speed_sample_thd(void *argv)
{
	int fan_speed[CLOVER10_FAN_TOTAL];
	uint64_t a[COUNTOF(fan_speed)];
	uint64_t b[COUNTOF(fan_speed)];
	uint64_t *p0 = a, *p1 = b, *s;
	clover_fan_control_t *fan;
	int i, j, index;
	int urgent;
	int dump = 0;

	RenameThreadF("fan_spd_thd");

	clover_fan_speed_get(p0, COUNTOF(fan_speed));

	while (!fan_speed_sample_thread_quit)
	{
		cgsleep_ms(opt_clover_fan_speed_sample_interval_ms);

		clover_fan_speed_get(p1, COUNTOF(fan_speed));

		urgent = 0;

		for (i = 0; i < COUNTOF(clover10_fans); i++)
		{
			fan = &clover10_fans[i];

			for (j = 0; j < fan->fan_count; j++)
			{
				index = CLOVER10_FAN_PER_FANCTRL * i + j;
				fan_speed[index] = (int)((p1[index] - p0[index]) * (1000.0 / opt_clover_fan_speed_sample_interval_ms) * 60);
				fan->fan_speed[j] = fan_speed[index];
			}

			if ((fan->chains_count > 0) && fan_speed_is_low(fan))
			{
				urgent = 1;
			}
		}

		s = p0;
		p0 = p1;
		p1 = s;

		fan_speed_sample_thread_inited = 1;

		if (urgent)
		{
			for (i = 0; i < COUNTOF(fan_speed); i++)
			{
				applog(LOG_ERR, "fan%d: %d rpm", i, fan_speed[i]);
			}
		}
		else if ((dump++ % 100) == 0)
		{
			for (i = 0; i < COUNTOF(fan_speed); i++)
			{
				applog(LOG_NOTICE, "fan%d: %d rpm", i, fan_speed[i]);
			}
		}
	}

	return NULL;
}

static void *voltage_control(void *v)
{
	clover_chain_t *chain = v;

	RenameThreadF("vol_ctrl_%s", chain->name);

	PID_init(&chain->voltage_pid, opt_clover_voltage_p, opt_clover_voltage_i, opt_clover_voltage_d, PID_Direction_Direct);
	// low limit is the ideal output voltage
	PID_SetOutputLimits(&chain->voltage_pid, 10000, 15500);
	PID_SetMode(&chain->voltage_pid, PID_Mode_Automatic);
	PID_SetSampleTime(&chain->voltage_pid, opt_clover_voltage_sample_interval_ms);
	chain->voltage_pid.mySetpoint = chain->startup_voltage_mv;
	chain->voltage_pid.ITerm = chain->startup_voltage_mv * opt_clover_voltage_levels;
	uint32_t last_output = 0;
	uint32_t c = 0;
	struct timeval last, now;
	cgtime(&last);
	while (chain->enabled)
	{
		float sum = 0;
		int count = 0;

		cgsleep_ms(opt_clover_voltage_sample_interval_ms);

		if (no_work)
		{
			chain->power->get_voltage(chain->power);
			continue;
		}

		for (int row = 0;row<chain->voltage_levels;row++)
		{
			float level_sum = 0;
			int level_count = 0;
			for (int col = 0;col<chain->level_chips;col++)
			{
				int i = row * chain->level_chips + col;

				if (chain->chips[i].voltage == 0)
					continue;

				level_sum += chain->chips[i].voltage;

				if (row % 2)
					level_sum += opt_clover_odd_level_adc_bias_mv / 1000;
				else
					level_sum += opt_clover_even_level_adc_bias_mv / 1000;

				level_count++;
			}

			if (level_count)
			{
				chain->level_voltages[row] = level_sum / level_count;
				sum += chain->level_voltages[row];
				count++;
			}
		}

		if (count)
		{
			chain->avg_voltage_mv = sum * 1000 / count;
			chain->voltage_pid.myInput = chain->avg_voltage_mv;
			PID_Compute(&chain->voltage_pid);

			uint32_t output = chain->voltage_pid.myOutput;
			output /= 10;
			output *= 10;

			cgtime(&now);

			if (tdiff(&now, &last) > opt_clover_power_timeout_s / 2 ||  last_output != output)
			{
				chain->power->set_voltage(chain->power, output);
				chain->power_voltage = output / 1000.0;
				last_output = output;

				cgtime(&last);
			}
		}
	}
	return NULL;
}

static void *yield_sampling(void *v)
{
	clover_chain_t *chain = v;
	while (42)
	{
		cgsleep_ms(opt_yield_sampling_interval_ms);
		if (no_work)
			continue;

		for (int i=0; i<chain->chip_count; i++)
		{
			clover_chip_t *chip = &chain->chips[i];

			int index = chip->yield_table_tail;//(chip->yield_table_head + chip->yield_table_length) % COUNTOF(chip->yield_table);
			chip->yield_table[index].cores = CLOVER_CORES_PER_CHIP - chip->disabled_core_count;
			chip->yield_table[index].diff1_nonces = chip->yield_diff1_nonces;

			if (chip->yield_table_length < COUNTOF(chip->yield_table))
				chip->yield_table_length++;

			chip->yield_table_tail = (chip->yield_table_tail + 1) % COUNTOF(chip->yield_table);
		}
	}
	return NULL;
}

static double yield_table_window(clover_chip_t *chip, clover_yield_item yield_table[], int yield_table_tail, int yield_table_length, int window)
{
	if (yield_table_length < window / 10)
		return -1;

	int length = COUNTOF(chip->yield_table);

	uint64_t cores = 0;
	int p = (yield_table_tail - 1 + length) % length;
	uint64_t diff1_end = yield_table[p].diff1_nonces;
	uint64_t diff1_start;
	for (int j=0;j<MIN(yield_table_length - 1, window);j++)
	{
		cores += yield_table[p].cores;
		p = (p - 1 + length) % length;
	}
	diff1_start = yield_table[p].diff1_nonces;	//the one just before the window start

	uint64_t hashes = cores * CLOVER_MULTI_CORE_FACTOR * chip->device_freq * 1000000 * opt_yield_sampling_interval_ms / 1000;	//hashes in window
	uint64_t diff1 = diff1_end - diff1_start;

	if (hashes)
		return 	(double)(diff1 << 32) / hashes;
	else
		return -1;
}

static void *global_tuning(void *v)
{
	clover_chain_t *chain = v;

	RenameThreadF("global_tn_%s", chain->name);

	int tuning = 10;

	applog(LOG_WARNING, "[%s]boosting power, opening %d quad-cores with interval of %d ms...", chain->name, CLOVER_CORES_PER_CHIP - tuning,  opt_clover_core_powerup_delay_ms);

	cgsleep_ms(1000);

	float voltage_step_mv = chain->startup_voltage_mv - chain->level_voltage_mv;
	voltage_step_mv /= CLOVER_CORES_PER_CHIP - tuning;
	for (int i = 0;i< CLOVER_CORES_PER_CHIP - tuning;i++)
	{
		for (int col=0;col<chain->level_chips;col++)
		{
			for (int row=0;row<chain->voltage_levels;row++)
			{
				int j = row * chain->level_chips + col;
				clover_chip_t *chip = &chain->chips[j];

				if (!clover_enable_core(chain->spi_fd, chip->id, chip->disabled_core_count - 1, true))
				{
					applog(LOG_WARNING, "[%s.%s] set coresfailed, ignored",chain->name, chip->name);
					continue;
				}
				chip->disabled_core_count--;

				if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 1))
				{
					applog(LOG_WARNING, "[%s.%s] get voltage failed, ignored",chain->name, chip->name);
					continue;
				}

				chain->voltage_pid.mySetpoint = chain->startup_voltage_mv - i * voltage_step_mv;

				if (opt_clover_core_powerup_delay_ms > 0)
					cgsleep_ms(opt_clover_core_powerup_delay_ms);
			}
		}
		applog(LOG_WARNING, "[%s] core %d started", chain->name, i);

		cgsleep_ms(5);
	}
	cgsleep_ms(1000);

	struct timeval preheat_start;
	cgtime(&preheat_start);
    uint64_t c = 0;//to reduce log
	while(42)
	{
		if (c++ % 10 == 0)
			applog(LOG_WARNING, "[%s] waiting for %.1f C to enter auto voltage control, current %.1f C", chain->name, opt_clover_target_temp, chain->avg_temp);
		struct timeval now;
		cgtime(&now);

		if (tdiff(&now, &preheat_start) > 120 || chain->avg_temp > opt_clover_target_temp)
		{
			zero_stats();
			chain->preheating = false;
			chain->voltage_pid.mySetpoint = chain->level_voltage_mv;
			break;
		}
		cgsleep_ms(2000);
	};
	applog(LOG_WARNING, "[%s] Starting auto voltage control", chain->name);

	pthread_create(&chain->yield_sampling_thread, NULL, yield_sampling, chain);

	PidType pid = {0};
	int sample_time = 5000;
	//use ID tunning, use slow approach to avoid power pike
	// ki : 0.002 mV / second / percent
    PID_init(&pid, 0, 0.002 * 100, 0.02, PID_Direction_Direct);
    PID_SetOutputLimits(&pid, -30, 30);
    PID_SetMode(&pid, PID_Mode_Automatic);
    PID_SetSampleTime(&pid, sample_time);
    pid.mySetpoint = opt_clover_tuning_factor;

    c = 0;
	while(chain->enabled)
	{
		cgsleep_ms(sample_time);

		if (opt_clover_no_global_tuning || no_work)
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

			memcpy(yield_table, chip->yield_table, sizeof(yield_table));
			yield_table_tail = chip->yield_table_tail;
			yield_table_length = chip->yield_table_length;

			chip->yield_short_term = yield_table_window(chip, yield_table, yield_table_tail, yield_table_length, opt_yield_sampling_window);
			chip->yield_long_term = yield_table_window(chip, yield_table, yield_table_tail, yield_table_length, opt_yield_sampling_window * 3);


			if (chip->yield_short_term >= 0)
			{
				sum += chip->yield_short_term;
				yield_count++;
			}
		}

		float current = chain->power->get_current(chain->power);
		if (current > 0)
		{
			chain->power_current = current;
		}

		if (yield_count)
		{
			chain->tuning_diff1_yield = sum / yield_count;

			pid.myInput = chain->tuning_diff1_yield;

			PID_Compute(&pid);

			float watt = chain->power_voltage * chain->power_current;

			// not over power or lower voltage
			if (watt <= opt_chain_power_limit || chain->voltage_pid.mySetpoint > chain->level_voltage_mv + pid.myOutput)
			{
				chain->voltage_pid.mySetpoint = chain->level_voltage_mv + pid.myOutput;

				if (c++ % 50 == 0)
					applog(LOG_WARNING, "global tuning for chain %s: %.4f, %.4f, %.3f, %.2f", chain->name, pid.myInput, pid.myOutput, chain->power_voltage, chain->power_voltage * chain->power_current);
			}
		}
	}
	return NULL;
}

static void *core_tuning(void *v)
{
	clover_chain_t *chain = v;

	RenameThreadF("core_tn_%s", chain->name);

	while(chain->enabled)
	{
		cgsleep_ms(500);
		if (no_work)
			continue;

		//track the least closing core count
		int min_closed_cores = 999;

		// calc the level bias
		for (int row=0;row<chain->voltage_levels;row++)
		{
			float avg = 0;
			int level_closed_cores = 0;
			for (int col=0;col<chain->level_chips;col++)
			{
				int i = row * chain->level_chips + col;
				avg += chain->chips[i].yield_long_term;
				level_closed_cores += chain->chips[i].disabled_core_count;
			}

			avg /= chain->level_chips;

			if (avg >= 0)
			{
				PidType *pid = &chain->level_bias_pid[row];
				pid->myInput = avg;
				PID_Compute(pid);
				chain->level_bias[row] = pid->myOutput;
//				applog(LOG_WARNING, "%.3f, %.3f", pid->myInput, pid->myOutput);
			}

//			chain->level_bias[row] = (avg - chain->avg_temp) * opt_clover_closing_voltage_bias / 1000;
//			chain->level_bias[row] = MIN(chain->level_bias[row], 0.015);
//			chain->level_bias[row] = MAX(chain->level_bias[row], -0.015);

			if (level_closed_cores < min_closed_cores)
				min_closed_cores = level_closed_cores;
		}

		if (min_closed_cores >= 1)
			chain->tuning_disabling_count--;	//too many disabling cores

		if (chain->tuning_disabling_count > 0)
		{
			//find min voltage level
			int row = 0;
			for (int i = 1;i < chain->voltage_levels;i++)
			{
				if (chain->level_voltages[i] + chain->level_bias[i] < chain->level_voltages[row] + chain->level_bias[row])
					row = i;
			}

			//find least disabled chip
			clover_chip_t *chip_row = chain->chips + (row * chain->level_chips);
			int col = 0;
			for (int i=1;i<chain->level_chips;i++)
			{
				if (chip_row[i].disabled_core_count < chip_row[col].disabled_core_count)
					col = i;
			}

			clover_chip_t *chip = &chip_row[col];

			if (clover_enable_core(chain->spi_fd, chip->id, chip->disabled_core_count, false))
			{
				chip->disabled_core_count++;
				chain->tuning_disabling_count--;
				applog(LOG_INFO, "Disabling 1 core of chip %s-%s(%d.%d), balance:%d", chain->name, chip_row[col].name, row, col, chain->tuning_disabling_count);
			}
		}
		else
		{
			//find max voltage level
			int row = 0;
			for (int i = 1;i < chain->voltage_levels;i++)
			{
				if (chain->level_voltages[i] + chain->level_bias[i] > chain->level_voltages[row] + chain->level_bias[row])
					row = i;
			}

			//find most disabled chip
			clover_chip_t *chip_row = chain->chips + (row * chain->level_chips);
			int col = 0;
			for (int i=1;i<chain->level_chips;i++)
			{
				if (chip_row[i].disabled_core_count > chip_row[col].disabled_core_count)
					col = i;
			}

			clover_chip_t *chip = &chip_row[col];

			if (chip->disabled_core_count == 0)
			{
				crlog(LOG_INFO, "no way to enable core for chain %s", chain->name);
				chain->tuning_disabling_count++;
				continue;
			}

			if (clover_enable_core(chain->spi_fd, chip->id, chip->disabled_core_count - 1, true))
			{
				chip->disabled_core_count--;
				chain->tuning_disabling_count++;
				applog(LOG_INFO, "Enabling 1 core of chip %s-%s(%d.%d), balance:%d", chain->name, chip_row[col].name, row, col, chain->tuning_disabling_count);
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
					float core_rate = (float)(CLOVER_CORES_PER_CHIP - chip->disabled_core_count) / CLOVER_CORES_PER_CHIP;
					float hashpower = chip->device_freq * 1000000.0 * CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR * core_rate;
					fprintf(fp, "R%-2dT%-2d  %3.0f  %3.1f  %3d  %3d  %3d  %3d  %6.2f%%  %6.2f%%|\t",
							chip->rxfifo,
							chip->txfifo,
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

			fprintf(fp, "Hashpower:%.0f MHz\tWU:%.2f\tyield:%.2lf%%\t%.3f V\t%.0f W\n", sum_hashpower / 1000000.0, sum_hashpower / 0xffffffffu / opt_clover_device_diff * 60,
					chain->tuning_diff1_yield * 100 ,
					chain->power_voltage,
					chain->power_current * chain->power_voltage
					);
			fprintf(fp, "\n");

			fclose(fp);
		}

		//tunning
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
				fprintf(fp, "%.1f, %.3f, %.1f, %.0f\n", chain->tuning_diff1_yield * 100, chain->power_voltage, chain->power_current, chain->power_current * chain->power_voltage);
			fclose(fp);
		}

		first = false;
		cgsleep_ms(1000);
	}
	return NULL;
}

static void *fan_control(void *argv)
{
    float last_tmp = 0;
    int last_pwm = 0;
    clover_fan_control_t *fan = argv;
    unsigned int c = 0;
    uint64_t t = 0;
	int fan_error = 0;
	int fan_error_max = opt_clover_fan_error_max_ms;

	RenameThreadF("fan_ctrl_%d", fan->id);

	fan_error_max /= fan->pid.SampleTime;

	while (!fan->exit)
    {
    	float min = 9999, max = 0;
		//get temp
    	int count = 0;
    	float sum = 0;

		if (!fan->chains_detected)
		{
			goto Continue;
		}

		if (fan->chains_count == 0)
		{
			fan->exit = true;
			break;
		}

		if (fan_speed_is_low(fan))
		{
			fan_error++;

			if (fan_error > fan_error_max)
			{
				clover10_shutdown_chains_and_fanctrl(fan);
                light_error_led();
				break;
			}
		}
		else
		{
			fan_error = 0;
		}

		for (int i=0;i<fan->chains_count;i++)
		{
			float chain_temp = 0;
			int chain_count = 0;

			clover_chain_t *chain = fan->chains[i];
			if (!chain->enabled)
				continue;

			if (t % 100 == 0)
			{
				// maintain chip temp updating when network down and scanwork function blocked
				float sum_temp = 0;
				float max_temp = -999;
				float min_temp = 999;
				for (int j=0; j<chain->chip_count; j++)
				{
					clover_chip_t *chip = &chain->chips[j];

					clover_get_temp(chain->spi_fd, chip->id, &chip->temp, chip->temp_offset, 4);

					sum_temp += chip->temp;
					max_temp = MAX(chip->temp, max_temp);
					min_temp = MIN(chip->temp, min_temp);
				}
				chain->avg_temp = sum_temp / chain->chip_count;
				chain->min_temp = min_temp;
				chain->max_temp = max_temp;
			}

			sum += chain->avg_temp;
			if (chain->avg_temp > max)
				max = chain->avg_temp;
			if (chain->avg_temp < min)
				min = chain->avg_temp;
			count++;
		}

		if (count)
		{
			//avg
			fan->pid.myInput = sum / count;

			if (max > opt_clover_target_temp * 1.3)
				fan->pid.myInput = max;
			PID_Compute(&fan->pid);
		}
		int pwm = (int)fan->pid.myOutput;
		int temp = (int)fan->pid.myInput;

		if (!clover_fan_percent(fan, fan->pid.myOutput))
			applog(LOG_WARNING, "[fan-%d] set fan pwm failed:%s", fan->id, strerror(errno));

		if (temp != last_tmp || pwm != last_pwm)
		{
			if (c++ % 500 == 0)
				applog(LOG_WARNING, "[fan-%d]: %s average temp:%d, PWM:%d%%", fan->id, temp > opt_clover_target_temp * 1.3 ?"OVERHEAT":"",  temp, pwm);
			last_tmp = temp;
			last_pwm = pwm;
		}

		t++;

Continue:
		cgsleep_ms(fan->pid.SampleTime);
    }

    clover_fan_percent(fan, 100);

    return NULL;
}

static bool clover10_bringup_chain(clover_chain_t *chain, int voltage_mv, float adjust_threshold)
{
	applog(LOG_WARNING, "Powering on chain %s with voltage %d mV", chain->name, chain->startup_voltage_mv);

	if (!gpio_set(chain->gpio_reset, true))
	{
		applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
		return false;
	}

	if (!chain->power->set_voltage(chain->power, chain->startup_voltage_mv * chain->voltage_levels) ||
		!chain->power->set_timeout(chain->power, 180) ||
		!chain->power->enable(chain->power, true))
	{
		applog(LOG_ERR, "power up failed of chain %s :%s", chain->name, strerror(errno));
		return false;
	}

	cgsleep_ms(3000);

	if (!gpio_set(chain->gpio_reset, false))
	{
		applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
		return false;
	}
	cgsleep_ms(100);

	applog(LOG_WARNING, "Setting chain %s speed to %d", chain->name, opt_clover_chain_speed);

	bool chain_failed = false;
	for (int row=0;row<chain->voltage_levels;row++)
	{
		for (int col=0;col<chain->level_chips && !chain_failed;col++)
		{
			clover_chip_t *chip = &chain->chips[row * chain->level_chips + col];
			applog(LOG_INFO, "setting up chip %s", chip->name);
#ifndef USE_CLOVER_FPGA
			if (!clover_set_pll(chain->spi_fd, chip->id, (int)(chip->device_freq)))
			{
				applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
				return false;
			}
#endif
			if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_SYSTEM, CLOVER_MASK_SYSTEM_SOFT_RESET | CLOVER_MASK_SYSTEM_PLL_OUTPUT))
			{
				applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
				return false;
			}

			if (!clover_set_difficulty(chain->spi_fd, chip->id, chip->device_diff))
			{
				applog(LOG_WARNING, "chip %s set difficulty failed, ignored", chip->name);
				return false;
			}

			if (!clover_enable_sensors(chain->spi_fd, chip->id, CLOVER_SENSORS_TEMP|CLOVER_SENSORS_VOLTAGE, true))
			{
				applog(LOG_WARNING, "chip %s enable sensors failed, ignored", chip->name);
				return false;
			}
			if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_NTIME, opt_clover_ntime_offset))
			{
				applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
				return false;
			}

			cgsleep_ms(1);

			if (!opt_clover_update_eeprom)
			{
				chip->temp_offset = (int)chain->eeprom.temp_offsets[row * chain->level_chips + col] + 200;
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
				chain->eeprom.temp_offsets[row * chain->level_chips + col] = chip->temp_offset - 200;
			}

			if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
			{
				applog(LOG_WARNING, "chip %s get voltage failed, ignored", chip->name);
				return false;
			}

			float thv = chain->startup_voltage_mv / 1000.0 * adjust_threshold;
			if (chip->voltage > thv)
			{
				clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK0, 0x1);
				applog(LOG_DEBUG, "chip %s voltage %.4f over %.4f, open 1 quad-core to lower the voltage", chip->name, chip->voltage, thv);

				cgsleep_ms(10);

				if (clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
				{
					applog(LOG_DEBUG, "chip %s new voltage %.4f", chip->name, chip->voltage);
				}
			}

			chip->enabled = true;
			applog(LOG_DEBUG, "setup finished:%s.%d", chain->name, chip->id);
			cgsleep_ms(10);
		}
	}
	applog(LOG_WARNING, "setup of chain %s with %d chips finished", chain->name, chain->chip_count);

	return true;
}

static void process_profile()
{
	if (!opt_clover_profile)
		return;

	if (strcmp("performance", opt_clover_profile) == 0)
	{
		opt_clover_level_voltage_mv = 335;
		opt_clover_device_freq = 550;
		opt_clover_tuning_factor = 0.995;
	}
	else if (strcmp("balance", opt_clover_profile) == 0)
	{
		opt_clover_level_voltage_mv = 323;
		opt_clover_device_freq = 520;
		opt_clover_tuning_factor = 0.985;
	}
	else if (strcmp("efficiency", opt_clover_profile) == 0)
	{
		opt_clover_level_voltage_mv = 320;
		opt_clover_device_freq = 400;
		opt_clover_tuning_factor = 0.975;
	}
	else
	{
		crlog(LOG_WARNING, "invalid profile:%s, ignored", opt_clover_profile);
	}
	return;
}

static void clover10_detect(bool hotplug)
{
	int i, j;
	if (hotplug)
		return;

	crcInit();
	clover_driver_init(0);
	crlog = _log;

	//process_profile();

    for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];
        KILL_HASH_LED(chain);

        for (int j=0;j<COUNTOF(chain->level_bias_pid);j++)
        {
        	PidType *pid = &chain->level_bias_pid[j];
        	// p: 5mV / 100%; 0.005 V / 100%;
        	// i: 1mV / 60s ; 0.001 V / 60s = 0.001 V / (60 * 10) 100 ms
        	PID_SetSampleTime(pid, opt_core_tuning_interval_ms);
        	PID_init(pid, 0.005, 0.001 / 600 * 100 , 0, PID_Direction_Reverse); //per percent
        	pid->mySetpoint = opt_clover_tuning_factor;
        	PID_SetOutputLimits(pid, -0.015, 0.015);
        	PID_SetMode(pid, PID_Mode_Automatic);
        }
    }

	//init fan control
	applog(LOG_WARNING, "fan_control:started with target temperature %.1f, min speed %d%%,  (Kp, Ki, Kd) = (%.2f, %.2f, %.2f)", opt_clover_target_temp, opt_clover_fan_min, opt_clover_fan_kp, opt_clover_fan_ki, opt_clover_fan_kd);
	for (i = 0; i<sizeof(clover10_fans) / sizeof(clover10_fans[0]); i++)
	{
		clover_fan_control_t *fan = &clover10_fans[i];
		fan->id = i;
		if (fan->soft_pwm)
		{
			if (!clover_soft_pwm_init(fan->pwm_gpio))
			{
				applog(LOG_ERR, "fan control %d init failed, exited.", i);
				return;
			}
		}
		else
		{
			if (!clover_hard_pwm_init(fan->pwm_gpio))
			{
				applog(LOG_ERR, "fan control %d init failed, exited.", i);
				return;
			}
		}

		if (!clover_fan_percent(fan, 100))
		{
			applog(LOG_ERR, "fan control %d init failed, exited.", i);
			return;
		}

	    PID_init(&fan->pid, opt_clover_fan_kp, opt_clover_fan_ki, opt_clover_fan_kd, PID_Direction_Reverse);
	    PID_SetMode(&fan->pid, PID_Mode_Manual);	//use default output until set to automatic
	    PID_SetOutputLimits(&fan->pid, opt_clover_fan_min, 100);
	    PID_SetSampleTime(&fan->pid, opt_clover_fan_control_interval_ms);
	    fan->pid.mySetpoint = opt_clover_target_temp;
	    fan->pid.myOutput = 100;	//default full

		if (pthread_create(&fan->thread, NULL, fan_control, fan))
		{
			applog(LOG_ERR, "failed to init fan control thread %d:%s", i, strerror(errno));
			return;
		}
	}

	static pthread_t led_thread;

	pthread_create(&led_thread, NULL, running_led_control, NULL);

	//create a thread for the fan speed sample.
	if (pthread_create(&fan_speed_sample_thread, NULL, fan_speed_sample_thd, NULL))
	{
		applog(LOG_ERR, "failed to init fan speed sample thread %s", strerror(errno));
		return;
	}
	while (!fan_speed_sample_thread_inited)
	{
		cgsleep_ms(10);
	}

	// setup chains, enabled chain at the end
	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

        KILL_HASH_LED(chain);

		if ((opt_clover_device_mask & (1<<i)) == 0)
		{
			applog(LOG_WARNING, "chain %s bypassed by device mask 0x%08x", chain->name, opt_clover_device_mask);
			continue;
		}

		if (!gpio_init_output(chain->gpio_reset, true, true))//default assert reset
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_reset, chain->name, strerror(errno));
			continue;
		}

		if (chain->gpio_plug && (!gpio_init_input(chain->gpio_plug, true) || !gpio_init_bias(chain->gpio_plug, "pull-up")))
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_plug, chain->name, strerror(errno));
			continue;
		}

		if (chain->gpio_plug && !gpio_get(chain->gpio_plug))
		{
			applog(LOG_WARNING, "chain %s absent, skipping", chain->name);
			continue;
		}

		//first set spi to default lowest speed to config chips
		chain->spi_speed = opt_clover_chain_speed;
		chain->spi_fd = clover_open_spi(chain->spi_bus, chain->spi_cs, chain->spi_speed);
		if (chain->spi_fd == -1)
		{
			applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spi_bus, chain->spi_cs,  strerror(errno));
			continue;
		}

		if (!chain->voltage_levels)
			chain->voltage_levels = opt_clover_voltage_levels;
		if (!chain->level_chips)
			chain->level_chips = opt_clover_level_chips;
		if (!chain->level_voltage_mv)
			chain->level_voltage_mv = opt_clover_level_voltage_mv;
		if (!chain->startup_voltage_mv)
			chain->startup_voltage_mv = opt_clover_level_voltage_start_mv;
		if (!chain->tuning_disabling_count)
			chain->tuning_disabling_count = opt_clover_closing_core;

		chain->chip_count = chain->voltage_levels * chain->level_chips;

		clover_chip_t *chips = calloc(chain->chip_count, sizeof(clover_chip_t));
		chain->chips = chips;
		for (j=chain->chip_count-1; j>=0; j--)
		{
			clover_chip_t *chip = &chips[j];
			chip->id = j + 1;
			chip->device_diff = opt_clover_device_diff;
			chip->device_freq = opt_clover_device_freq - (opt_clover_freq_bias * opt_clover_device_freq) * (1 - fabs(((float)j / chain->chip_count) - 0.5) / 0.5);
			chip->flush = true;
			chip->temp_offset = 260;
			chip->disabled_core_count = CLOVER_CORES_PER_CHIP;
			chip->yield_long_term = -1;
			chip->yield_short_term = -1;
			memset(chip->core_status, ' ', CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR);
			sprintf(chip->name, "C10-%d.%d", i, chip->id);
		}

		if (opt_clover_dummy_power)
			chain->power = power_init_dummy();
		else
			chain->power = power_init_g1173hi(chain->i2c_bus, chain->power_channel);
		if (!chain->power)
		{
			applog(LOG_ERR, "power init failed chain %s :%s", chain->name, strerror(errno));
			continue;
		}

		if (opt_clover_update_eeprom||!clover_eeprom_read(chain, &chain->eeprom))
		{
			applog(LOG_WARNING, "updating eeprom of chain %s", chain->name);
			opt_clover_update_eeprom = true;

			memset(&chain->eeprom, 0, sizeof(chain->eeprom));
		}
		else if (chain->eeprom.magic != CLOVER10_EEPROM_MAGIC || (chain->eeprom.version & 0xf0) != (CLOVER10_EEPROM_VERSION & 0xf0))
		{
			applog(LOG_ERR, "eeprom info mismatch, chain %s skipped. magic:0x%02x/0x%02x, version:0x%02x/0x%02x", chain->name, chain->eeprom.magic, CLOVER10_EEPROM_MAGIC, chain->eeprom.version, CLOVER10_EEPROM_VERSION);
			applog(LOG_ERR, "run cgminer again with --clover-update-eeprom to force overwrite eeprom");
			continue;
		}
		else
		{
			applog(LOG_WARNING, "eeprom read successfully for chain %s, hardware version %d.%d", chain->name, chain->eeprom.version >> 4, chain->eeprom.version & 0xf);
		}
		chain->enabled = true;
	}

	float max_board_temp;
	float target_temp = 35;
	int c = 0;//reduce log
	do
	{
		max_board_temp = -40;
		for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
		{
			clover_chain_t *chain = &clover10_chains[i];
			if (chain->enabled)
			{
				if (clover_read_board_temp(chain, &chain->board_temp) &&
						chain->board_temp > max_board_temp)
				{
					max_board_temp = chain->board_temp;
				}
				if (c % 10 == 0)
					applog(LOG_WARNING, "board-%s temp %.1f C, target %.1f C", chain->name, chain->board_temp, target_temp);
			}
		}
		c++;
		cgsleep_ms(1000);
	}while(max_board_temp > target_temp);


	// start initializing, disable chain on error
	applog(LOG_INFO, "Brining up Chains");
	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

		if (!chain->enabled)
			continue;

		if (fan_speed_is_low(chain->fan))
		{
			applog(LOG_ERR, "chain %s: fan speed is low, skip the chain.", chain->name);

            cgevent_add(LOG_ERR, "Chain %s disabled due to fan-%d error", chain->name, chain->fan->id);

            chain->enabled = false;
			continue;
		}

		bool chain_broughtup = false;
		float thresholds[] = {1.05, 1.03, 1.01};
		int retry = 0;

		for (int j=0;(j<sizeof(thresholds)/sizeof(thresholds[0])) && !chain_broughtup;j++)
		{
			for (int i = 0; i < opt_clover_chain_retries; i++)
			{
				if (retry)
				{
					applog(LOG_ERR, "chain %s failed, retrying %d in %d seconds with new voltage %d mV and threshold %.3f", chain->name, retry, opt_clover_chain_retry_interval_s, chain->startup_voltage_mv, thresholds[j]);
					cgsleep_ms(opt_clover_chain_retry_interval_s * 1000);
				}

				if ((chain_broughtup = clover10_bringup_chain(chain, chain->startup_voltage_mv + i * 10, thresholds[j])))
				{
					chain->startup_voltage_mv += i * 10;
					break;
				}

				gpio_set(chain->gpio_reset, true);
				chain->power->enable(chain->power, false);

				applog(LOG_WARNING, "chain %s init failed, current voltages:", chain->name);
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
				retry++;
			}
		}

		if (!chain_broughtup)
		{
			applog(LOG_ERR, "chain %s failed, skipping", chain->name);
			chain->enabled = false;
			continue;
		}

		if (opt_clover_update_eeprom)
		{
			clover_eeprom_write(chain, &chain->eeprom);
		}

		//add to fan_control
		chain->fan->chains[chain->fan->chains_count++] = chain;
		PID_SetMode(&chain->fan->pid, PID_Mode_Automatic);	//can be called repeatedly

	}

	for (i = 0; i < COUNTOF(clover10_fans); i++)
	{
		clover_fan_control_t *fan = &clover10_fans[i];

		if (fan->chains_count > 0)
		{
			if (fan_speed_is_low(fan))
			{
				clover10_shutdown_chains_and_fanctrl(fan);
			}
		}

		fan->chains_detected = 1;
	}

	for (i = 0; i < COUNTOF(clover10_chains); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

		if (chain->enabled)
		{
			//create cgpu for the chip
			struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
			cgpu->drv = &clover10_drv;
			cgpu->name = chain->name;
			cgpu->threads = 1;
			cgpu->device_data = chain;
			add_cgpu(cgpu);

            LIGHT_HASH_LED(chain);
		}
		else
		{
			light_error_led();
		}
	}

	return;
}

bool clover10_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;

	chain->power->set_timeout(chain->power, opt_clover_power_timeout_s);

	cgsleep_ms(10);//TODO add mutex to power

	pthread_create(&chain->voltage_thread, NULL, voltage_control, chain);

	if (opt_clover_status)
	{
		if (pthread_create(&chain->status_thread, NULL, status_report, chain))
		{
			applog(LOG_ERR, "failed to init status report thread:%s", strerror(errno));
		}
	}

	chain->preheating = true;

	PID_SetTunings(&chain->voltage_pid, opt_clover_voltage_p, opt_clover_voltage_i, opt_clover_voltage_d);

	pthread_create(&chain->tuning_core_thread, NULL, core_tuning, chain);
	pthread_create(&chain->tuning_global_thread, NULL, global_tuning, chain);

	cgtime(&chain->init_time);
	return true;
}

static int64_t clover10_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;
	static uint8_t subid_table[] = {0, 2, 4, 8};
	static bool f = false;
	int64_t hashes = 0;
	applog(LOG_INFO, "Clover10 %s running scanwork", chain->name);

	uint8_t i;

	if (cgpu->shutdown)
		return 0;

	if (chain->spi_errors > opt_clover_spi_error_threshold)
	{
		applog(LOG_ERR, "chain %s failed too much (%d), disabling.", chain->name, chain->spi_errors);
		chain->enabled = false;
		chain->power->enable(chain->power, false);
        HEARTBEAT_HASH_LED(chain);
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
		int32_t nonces = 0;
		clover_chip_t *chip = &chain->chips[j];

		if (!chip->enabled)
			continue;

		if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 1))
		{
			applog(LOG_WARNING, "[%s.%s] get voltage failed, ignored",chain->name, chip->name);
			chip->voltage = 0;
			chain->spi_errors++;
		}

		int temp_raw;
		if (!clover_update_fifo_status2(chain->spi_fd, chip->id, &chip->rxfifo, &chip->txfifo, &temp_raw))
		{
			applog(LOG_ERR, "update status for chip %s failed", chip->name);
			chip->temp = 0;
			chain->spi_errors++;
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
				chain->spi_errors++;
				continue;
			}

			if (cgpu->last_nonce == result.nonce)
			{
				if (!chain->preheating)
					applog(LOG_WARNING, "nonce duplicated[%08x]", result.nonce);
				continue;
			}
			if (result.jobid >= CLOVER10_PENDING_WORKS)
			{
				if (!chain->preheating)
					applog(LOG_ERR, "jobid invalid [%08x]", result.jobid);
				continue;
			}
			if (result.subid >= CLOVER10_VMASK_NUM)
			{
				if (!chain->preheating)
					applog(LOG_ERR, "subid invalid [%08x]", result.subid);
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
				applog(LOG_DEBUG, "invalid nonce of core id %d from chip %s.%s, nonce:%08x", core_id, chain->name, chip->name, result.nonce);
			}
			else if (!submit_nonce(thr, work, result.nonce))
			{
				applog(LOG_DEBUG, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
				chip->name,
				result.jobid,
				result.subid,
				result.nonce,
				result.ntime);
//				dumpwork(work, result.nonce, result.subid);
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

	if (hashes)
		shot_running_led = true;

	cgsleep_ms(10);

	return hashes;
}

static bool clover10_queue_full(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	if (cgpu->shutdown)
	{
		applog(LOG_ERR, "shutdown");
		return true;
	}

//	if (chain->preheating)
//		return true;

	while (42)
	{
		//find min rx queue chip
		clover_chip_t *target = NULL;
		for (int i=0;i<chain->chip_count;i++)
		{
			clover_chip_t *chip = &chain->chips[i];
			if (!chip->enabled)
				continue;
			if (chip->flush)
			{
				chip->rxfifo = 0;
				target = chip;
				break;
			}
			if (chip->rxfifo < opt_clover_rx_fifo_length && (!target || chip->rxfifo < target->rxfifo))
				target = chip;
		}

		if (!target)
			break;	//no chip anymore, full

		struct work *work = get_queued(cgpu);

		if (!work)
			return false;	//try later

		//send work for target
		if (target->works[target->next_work_index])
		{
			work_completed(cgpu, target->works[target->next_work_index]);
		}
		target->works[target->next_work_index] = work;
		work->work_index = target->next_work_index;
		target->next_work_index = (target->next_work_index + 1) % CLOVER10_PENDING_WORKS;

		if (!clover_send_work(chain->spi_fd, target->id, work->midstates, work->data, work->work_index, target->flush))
		{
			applog(LOG_ERR, "write work to chip %s failed", target->name);
		}
		target->flush = false;
		target->rxfifo++;
	}
	return true;
}

static void clover10_flush_work(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	uint8_t chip_id;
	applog(LOG_WARNING, "mark flush the queue");
	for (chip_id=0;chip_id<chain->chip_count;chip_id++)
	{
		clover_chip_t *chip = &chain->chips[chip_id];

		if (!chip->enabled)
			continue;

		chip->flush = true;	//标记清空队列
	}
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
		chain->voltage_pid.myOutput,
		chain->fan->pid.myOutput
		);
}

static void clover_thread_shutdown(struct thr_info *thr)
{
    if ((thr != NULL) && (thr->cgpu != NULL)) {
    	clover_chain_t *chain = thr->cgpu->device_data;
    	chain->enabled = false;
    	//pthread_mutex_lock(&chain->voltage_running_mutex);
        applog(LOG_WARNING, "chain %s: power down", chain->name);
        //delay for the threads
        cgsleep_ms(500);
		gpio_set(chain->gpio_reset, true);
		chain->power->enable(chain->power, false);
		chain->fan->exit = true;
//		pthread_join(chain->voltage_thread, NULL);
		cgsleep_ms(500);
    }
}

static void clover_zero_stats(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	for (int i=0;i<chain->chip_count;i++)
	{
		chain->chips[i].yield_nonces = 0;
	}
}

static struct api_data *clover_api_stats(struct cgpu_info *cgpu)
{
    struct api_data *root = NULL;
    clover_chain_t *chain = (clover_chain_t *)cgpu->device_data;
    char *enabled;
	char buffer[16];
	int i;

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
    root = api_add_volts(root, "Voltage", &chain->voltage_pid.myOutput, true);
    root = api_add_temp(root, "Fan Duty", &chain->fan->pid.myOutput, true);

	for (i = 0; i < chain->fan->fan_count; i++)
	{
		snprintf(buffer, sizeof(buffer), "Fan%d Speed", i);
		root = api_add_int(root, buffer, &chain->fan->fan_speed[i], true);
	}

    return root;
}

struct device_drv clover10_drv = {
	.drv_id = DRIVER_clover10,
	.dname = "Clover10",
	.name = "Clover10",
	.drv_detect = clover10_detect,
	.thread_init = clover10_thread_init,
	.hash_work = hash_queued_work,
	.scanwork = clover10_scanwork,
	.queue_full = clover10_queue_full,
	.flush_work = clover10_flush_work,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
	.thread_shutdown = clover_thread_shutdown,
	.zero_stats = clover_zero_stats,
    .get_api_stats = clover_api_stats
};
