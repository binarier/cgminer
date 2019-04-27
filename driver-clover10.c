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
#include "clover-crc.h"
#include "clover-driver.h"

int opt_clover_spi_speed = CLOVER10_SPI_DEFAULT_SPEED;
int opt_clover_chain_speed = CLOVER10_SPI_DEFAULT_SPEED;
bool  opt_clover_fake_pow = false;
int opt_clover_ntime_offset = 60;
int opt_clover_update_interval = 60;
int opt_clover_rx_fifo_length = 8;
int opt_clover_device_diff = 4096;
int opt_clover_pool_interval_ms = 100;
int opt_clover_device_freq = 100;
float opt_clover_freq_bias = 0;		// greatest freq diff / target freq
int opt_clover_chip_voltage = 350;
bool opt_clover_dump_work = true;
int opt_clover_voltage_levels = 35;
int opt_clover_level_chips = 3;
int opt_clover_level_voltage_mv = 320;
int opt_clover_level_voltage_start_mv = 400;
int opt_clover_power_timeout_s = 30;
int opt_clover_core_powerup_delay_ms = 2;
bool opt_clover_dummy_power = false;
float opt_clover_fan_kp = 15;
float opt_clover_fan_ki = 0.3;
float opt_clover_fan_kd = 0.5;
float opt_clover_fan_min = 10;
float opt_clover_target_temp = 65;
int opt_clover_fan_control_interval_ms = 200;
char *opt_clover_status = NULL;
int opt_clover_baseline_temp = 22;
int opt_clover_voltage_sample_interval_us = 10000;
float opt_clover_voltage_p = 35;
float opt_clover_voltage_i = 3;
float opt_clover_voltage_d = 1;
bool opt_clover_update_eeprom = false;
float opt_clover_odd_level_adc_bias_mv = 3;
float opt_clover_even_level_adc_bias_mv = 1.2;

pthread_t status_thread;
pthread_t fan_control_thread;

static clover_fan_control_t clover10_fans[] = {
		//PL
		{.pwm_gpio = 352 + 0 * 32 + 10, .reversed_polarity=true},
		{.pwm_gpio = 352 + 0 * 32 + 11, .reversed_polarity=true},
		{.pwm_gpio = 352 + 0 * 32 + 12, .reversed_polarity=true},
};

// hardware layout
// gpio / 1000 for gpiochip n
#ifndef USE_CLOVER_FPGA
static clover_chain_t clover10_chains[] = {
									//PG?                       PE?
		{.name = "0",  .gpio_reset = 32 * 6 + 0, .gpio_plug = 32 * 4 + 1,		.spi_bus = 1,	.spi_cs = 0, .i2c_bus = 1, .power_channel = 2, .led = "hash_led0", .fan = &clover10_fans[0], .eeprom_addr = 0x50, .board_temp_addr = 0x48, .tuning_disabling_count = 300},
		{.name = "1",  .gpio_reset = 32 * 6 + 1, .gpio_plug = 32 * 4 + 3,       .spi_bus = 1,	.spi_cs = 1, .i2c_bus = 1, .power_channel = 1, .led = "hash_led1", .fan = &clover10_fans[0], .eeprom_addr = 0x51, .board_temp_addr = 0x49, .tuning_disabling_count = 300},
		{.name = "2",  .gpio_reset = 32 * 6 + 2, .gpio_plug = 32 * 4 + 5,		.spi_bus = 1,	.spi_cs = 2, .i2c_bus = 1, .power_channel = 0, .led = "hash_led2", .fan = &clover10_fans[0], .eeprom_addr = 0x52, .board_temp_addr = 0x4a, .tuning_disabling_count = 300},
//		{.name = "3",  .gpio_reset = 32 * 6 + 3, .gpio_plug = 32 * 4 + 7,       .spi_bus = 1,	.spi_cs = 3, .i2c_bus = 2, .power_channel = 0, .led = "hash_led3", .fan = &clover10_fans[1]},
//		{.name = "4",  .gpio_reset = 32 * 6 + 4, .gpio_plug = 32 * 4 + 9,       .spi_bus = 1,	.spi_cs = 4, .i2c_bus = 2, .power_channel = 1, .led = "hash_led4", .fan = &clover10_fans[1]},
//		{.name = "5",  .gpio_reset = 32 * 6 + 5, .gpio_plug = 32 * 4 + 11,      .spi_bus = 1,	.spi_cs = 5, .i2c_bus = 2, .power_channel = 2, .led = "hash_led5", .fan = &clover10_fans[1]},
//		{.name = "6",  .gpio_reset = 32 * 6 + 6, .gpio_plug = 32 * 4 + 15,      .spi_bus = 1,	.spi_cs = 6, .i2c_bus = 3, .power_channel = 0, .led = "hash_led6", .fan = &clover10_fans[2]},
//		{.name = "7",  .gpio_reset = 32 * 6 + 7, .gpio_plug = 32 * 4 + 17,      .spi_bus = 1,	.spi_cs = 7, .i2c_bus = 3, .power_channel = 1, .led = "hash_led7", .fan = &clover10_fans[2]},
//		{.name = "8",  .gpio_reset = 32 * 6 + 8, .gpio_plug = 32 * 0 + 3 + 352, .spi_bus = 1,	.spi_cs = 8, .i2c_bus = 3, .power_channel = 2, .led = "hash_led8", .fan = &clover10_fans[2]},	//PL3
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

static void panic(char *message)
{
	applog(LOG_ERR, "[panic] %s:%s", message, strerror(errno));
	for (int i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];
		if (chain->power)
			chain->power->enable(chain->power,false);
	}
	exit(-1);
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

void *voltage_thread(void *v)
{
	clover_chain_t *chain = v;
	PID_init(&chain->voltage_pid, opt_clover_voltage_p, opt_clover_voltage_i, opt_clover_voltage_d, PID_Direction_Direct);
	// low limit is the ideal output voltage
	PID_SetOutputLimits(&chain->voltage_pid, 10000, opt_clover_level_voltage_start_mv * opt_clover_voltage_levels);
	PID_SetMode(&chain->voltage_pid, PID_Mode_Automatic);
	PID_SetSampleTime(&chain->voltage_pid, opt_clover_voltage_sample_interval_us);
	chain->voltage_pid.mySetpoint = opt_clover_level_voltage_start_mv;
	chain->voltage_pid.ITerm = opt_clover_level_voltage_start_mv * opt_clover_voltage_levels;
	uint32_t last_output = 0;
	uint32_t c = 0;
	while (chain->enabled)
	{
		usleep(opt_clover_voltage_sample_interval_us);

		pthread_mutex_lock(&chain->voltage_running_mutex);

		float sum = 0;
		int count = 0;
		for (int row = 0;row<chain->voltage_levels;row++)
		{
			float level_sum = 0;
			int level_count = 0;
			for (int col = 0;col<chain->level_chips;col++)
			{
				int i = row * chain->level_chips + col;
				if (!clover_get_voltage(chain->spi_fd, chain->chips[i].id, &chain->chips[i].voltage, 1))
				{
					applog(LOG_ERR, "read voltage of chip %s failed", chain->chips[i].name);
					chain->chips[i].voltage = -1;
					continue;
				}
				if (row % 2)
					chain->chips[i].voltage += opt_clover_odd_level_adc_bias_mv / 1000;
				else
					chain->chips[i].voltage += opt_clover_even_level_adc_bias_mv / 1000;

				level_sum += chain->chips[i].voltage;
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
			chain->avg_voltage = sum * 1000 / count;
			chain->voltage_pid.myInput = chain->avg_voltage;
			PID_Compute(&chain->voltage_pid);

			uint32_t output = chain->voltage_pid.myOutput;
			output /= 5;
			output *= 5;

			if (last_output != output)
			{
				chain->power->set_voltage(chain->power, output);
				if (c++ % 40 == 0)
					crlog(LOG_WARNING, "[%s]input:%.1f mV target: %.1f mV output:%.1f mV", chain->name, chain->voltage_pid.myInput, chain->voltage_pid.mySetpoint, chain->voltage_pid.myOutput);
				last_output = output;
			}
		}
		pthread_mutex_unlock(&chain->voltage_running_mutex);

	}
	return NULL;
}

void *tuning_core(void *v)
{
	clover_chain_t *chain = v;
	while(chain->enabled)
	{
		cgsleep_ms(1000);
		if (chain->tuning_disabling_count > 0)
		{
			//find min voltage level
			int row = 0;
			for (int i = 1;i < chain->voltage_levels;i++)
			{
				if (chain->level_voltages[i] < chain->level_voltages[row])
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
				applog(LOG_WARNING, "Disabling 1 core of chip %s-%s(%d.%d), balance:%d", chain->name, chip_row[col].name, row, col, chain->tuning_disabling_count);
			}
		}
		else
		{
			//find max voltage level
			int row = 0;
			for (int i = 1;i < chain->voltage_levels;i++)
			{
				if (chain->level_voltages[i] > chain->level_voltages[row])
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
				crlog(LOG_WARNING, "no way to enable core for chain %s", chain->name);
				continue;
			}

			if (clover_enable_core(chain->spi_fd, chip->id, chip->disabled_core_count - 1, true))
			{
				chip->disabled_core_count--;
				chain->tuning_disabling_count++;
				applog(LOG_WARNING, "Enabling 1 core of chip %s-%s(%d.%d), balance:%d", chain->name, chip_row[col].name, row, col, chain->tuning_disabling_count);
			}
		}
	}
	return NULL;
}

static bool soft_pwm_init(int gpio)
{
	char buf[200], val[100];
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d", gpio);
	if (access(buf, F_OK))
	{
		//export soft pwm
		sprintf(buf, "%d", gpio);
		if (!echofile("/sys/class/soft_pwm/export", buf))
			return false;
		usleep(100 * 1000);
	}
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/period_ns", gpio);
	sprintf(val, "%d", CLOVER10_FAN_CONTROL_PERIOD_NS);
	if (!echofile(buf, val))
		return false;
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/duty_cycle_ns", gpio);
	if (!echofile(buf, "0"))
		return false;
	return true;
}

static bool soft_pwm_set(int gpio, int duty_cycle_ns)
{
	char buf[200], val[100];
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/duty_cycle_ns", gpio);
	sprintf(val, "%d", duty_cycle_ns);
	if (!echofile(buf, val))
		return false;
	return true;
}

void *status_report(void *argv)
{
	volatile clover_chain_t *chain = argv;

	while (chain->enabled)
	{
		FILE *fp;
		char buf[1000];
		sprintf(buf, "%s-%s", opt_clover_status, chain->name);
		fp = fopen(buf, "w");
		if (!fp)
		{
			applog(LOG_ERR, "open file %s failed:%s", buf, strerror(errno));
		}
		else
		{
			float sum_hashpower = 0;
			for (int row=0;row<chain->voltage_levels;row++)
			{
				clover_chip_t *r = chain->chips + row * chain->level_chips;
				//TODO use iteration to respect chain->level_chips
				fprintf(fp, "%d\t%.1f\t%.1f\t%d\t%d\t", row,
						chain->level_voltages[row] * 1000,
						(r[0].temp + r[1].temp + r[2].temp)/3,
						r[0].yield_nonces + r[1].yield_nonces + r[2].yield_nonces,
						r[0].disabled_core_count + r[1].disabled_core_count + r[2].disabled_core_count);
				for (int col=0;col<chain->level_chips;col++)
				{
					clover_chip_t *chip = r + col;
					float core_rate = (float)(CLOVER_CORES_PER_CHIP - chip->disabled_core_count) / CLOVER_CORES_PER_CHIP;
					float hashpower = chip->device_freq * 1000000.0 * CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR * core_rate;
					fprintf(fp, "R%-2dT%-2d  %3.0f  %3.1f  %3d  %3d  %3d  %3d  %5.2f%%|\t",
							chip->rxfifo,
							chip->txfifo,
							chip->voltage * 1000,
							chip->temp,
							chip->temp_offset,
							chip->device_freq,
							chip->yield_nonces,
							chip->disabled_core_count,
							chip->tuning_diff1_yield  / (hashpower / 0xffffffffu) * 100
							);
					sum_hashpower += hashpower;
				}
				fprintf(fp, "\n");
			}

			fprintf(fp, "Hashpower:%.0f MHz\tWU:%.2f\tyield:%.2f%%\n", sum_hashpower / 1000000.0, sum_hashpower / 0xffffffffu / opt_clover_device_diff * 60,
					chain->tuning_diff1_yield  / (sum_hashpower / 0xffffffffu) * 100);
//			fprintf(fp, "\n");
//
//			for (int i=0;i<chain->chip_count;i++)
//			{
//				clover_chip_t *chip = chain->chips + i;
//
//				fprintf(fp, "chip %d\n", chip->id);
//
//				for (int row=0;row<CLOVER_MULTI_CORE_FACTOR;row++)
//				{
//					for (int col=0;col<CLOVER_CORES_PER_CHIP;col++)
//					{
//						fprintf(fp, "%3d ", chip->core_results[col * CLOVER_MULTI_CORE_FACTOR + row]);
//					}
//					fprintf(fp, "\n");
//				}
//			}

			fclose(fp);
		}
		cgsleep_ms(1000);
	}
	return NULL;
}

bool fan_set_percent(clover_fan_control_t *fan, float percent)
{
	int duty_cycle_ns = percent / 100 * CLOVER10_FAN_CONTROL_PERIOD_NS;
	if (fan->reversed_polarity)
		duty_cycle_ns = CLOVER10_FAN_CONTROL_PERIOD_NS - duty_cycle_ns;
	return soft_pwm_set(fan->pwm_gpio, duty_cycle_ns);
}

void *fanctrl(void *argv)
{
    float last_tmp = 0;
    int last_pwm = 0;
    clover_fan_control_t *fan = argv;
    unsigned int c = 0;
    while(!fan->exit)
    {
    	float min = 9999, max = 0;
		//get temp
    	int count = 0;
    	float sum = 0;
		for (int i=0;i<fan->chains_count;i++)
		{
			float chain_temp = 0;
			int chain_count = 0;

			clover_chain_t *chain = fan->chains[i];
			if (!chain->enabled)
				continue;

			for (int j=0;j<chain->chip_count;j++)
			{
				clover_chip_t *chip = &chain->chips[j];
				if (!clover_get_temp(chain->spi_fd, chip->id, &chip->temp, chip->temp_offset, 1))
				{
					applog(LOG_WARNING, "[fan-%d] get voltage of chip %s.%s failed", fan->id, chain->name, chip->name);
				}
				else
				{
					chain_temp += chip->temp;
					chain_count++;
				}
				cgsleep_us(10);
			}

			if (chain_count)
			{
				chain->avg_temp = chain_temp / chain_count;
				sum += chain->avg_temp;
				if (chain->avg_temp > max)
					max = chain->avg_temp;
				if (chain->avg_temp < min)
					min = chain->avg_temp;
				count++;
			}
		}

		if (count)
		{
			//avg
			//fan->pid.myInput = sum / count;

			//max/min
			if (max > 85)
				fan->pid.myInput = max;
			else
				fan->pid.myInput = min;
			PID_Compute(&fan->pid);
		}
		int pwm = (int)fan->pid.myOutput;
		int temp = (int)fan->pid.myInput;

		if (!fan_set_percent(fan, fan->pid.myOutput))
			applog(LOG_WARNING, "[fan-%d] set fan pwm failed:%s", fan->id, strerror(errno));

		if (temp != last_tmp || pwm != last_pwm)
		{
			if (c++ % 10 == 0)
				applog(LOG_WARNING, "[fan-%d]: %s tmp:%d, pwm:%d%%", fan->id, temp > 95 ?"OVERHEAT":"",  temp, pwm);
			last_tmp = temp;
			last_pwm = pwm;
		}
		cgsleep_ms(fan->pid.SampleTime);
    }

    fan_set_percent(fan, 100);

    return NULL;
}

static bool read_board_temp(clover_chain_t *chain, float *temp)
{
	bool ret;
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/hwmon", chain->i2c_bus, chain->board_temp_addr);

    struct dirent **namelist;
    int n;
    n = scandir(buf, &namelist, NULL, alphasort);
    if (n < 0)
    {
    	applog(LOG_WARNING, "dir %s scan failed", buf);
    	return false;
    }
    else
    {
    	char input[200];
    	if (n < 3)
    	{
    		applog(LOG_WARNING, "hwmon file not found");
    	}
    	else
    	{
        	sprintf(input, "%s/%s/temp1_input", buf, namelist[2]->d_name);
    	}
    	while (n--)
    		free(namelist[n]);
        free(namelist);

        ssize_t s;
    	if (!file_readall(input, buf, sizeof(buf), &s))
    	{
    		applog(LOG_ERR, "read temp sensor %s failed", input);
    		return false;
    	}
    	buf[s] = 0;
    	*temp = strtof(buf, NULL) / 1000;
    }

	return true;
}
static bool eeprom_read(clover_chain_t *chain, clover_eeprom_t *eeprom)
{
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);
	int n;
	if (!file_readall(buf, (char *)eeprom, sizeof(*eeprom), NULL))
	{
		applog(LOG_WARNING, "failed to read eeprom data");
		return false;
	}

	crc crc8 = crcFast((unsigned char *)eeprom, sizeof(*eeprom)-1);

	if (crc8 != eeprom->crc8)
	{
		applog(LOG_WARNING, "eeprom crc8 not valid");
		return false;
	}

	if (eeprom->magic != CLOVER10_EEPROM_MAGIC)
	{
		applog(LOG_WARNING, "eeprom magic byte not valid");
		return false;
	}

	//TODO verify version

	return true;
}

static bool eeprom_write(clover_chain_t *chain, clover_eeprom_t *eeprom)
{
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);
	eeprom->magic = CLOVER10_EEPROM_MAGIC;
	eeprom->version = 0;	//TODO add
	eeprom->crc8 = crcFast((unsigned char *)eeprom, sizeof(*eeprom)-1);

	if (!file_writeall(buf, (char *)eeprom, sizeof(*eeprom)))
	{
		applog(LOG_WARNING, "failed to write eeprom data");
		return false;
	}
	return true;
}

static void clover10_detect(bool hotplug)
{
	int i, j;
	if (hotplug)
		return;

	crcInit();
	clover_driver_init(0);
	crlog = _log;
	
	//init fan control
	applog(LOG_WARNING, "fanctrl:started with target temperature %.1f, min speed %.0f%%,  (Kp, Ki, Kd) = (%.2f, %.2f, %.2f)", opt_clover_target_temp, opt_clover_fan_min, opt_clover_fan_kp, opt_clover_fan_ki, opt_clover_fan_kd);
	for (i = 0; i<sizeof(clover10_fans) / sizeof(clover10_fans[0]); i++)
	{
		clover_fan_control_t *fan = &clover10_fans[i];
		fan->id = i;
		if (!soft_pwm_init(fan->pwm_gpio))
		{
			applog(LOG_ERR, "fan control %d init failed, exited.", i);
			return;
		}

		if (!fan_set_percent(fan, 100))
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

		if (pthread_create(&fan_control_thread, NULL, fanctrl, fan))
		{
			applog(LOG_ERR, "failed to init fan control thread %d:%s", i, strerror(errno));
			return;
		}
	}

	applog(LOG_INFO, "Initializing Chains");

	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];
		float board_temp = 0;
		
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
			applog(LOG_WARNING, "chain %d absent, skipping", i);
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
			chain->level_chips = 3;
		if (!chain->level_voltage_mv)
			chain->level_voltage_mv = opt_clover_level_voltage_mv;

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


		clover_eeprom_t eeprom = {0};
		if (opt_clover_update_eeprom||!eeprom_read(chain, &eeprom))
		{
			applog(LOG_INFO, "updating eeprom of chain %s", chain->name);
			opt_clover_update_eeprom = true;

			memset(&eeprom, 0, sizeof(eeprom));

			if (!read_board_temp(chain, &board_temp))
			{
				applog(LOG_ERR, "failed to read board temp as temperature baseline, skipping chain %s", chain->name);
				continue;
			}
		}
		else
		{
			applog(LOG_WARNING, "eeprom read successfully for chain %s", chain->name);
		}

		// >>>>>>> end of setup <<<<<<<<<

		applog(LOG_WARNING, "Powering on chain %s", chain->name);
		if (!chain->power->set_voltage(chain->power, opt_clover_level_voltage_start_mv * chain->voltage_levels) ||
			!chain->power->set_timeout(chain->power, opt_clover_power_timeout_s) ||
			!chain->power->enable(chain->power, true))
		{
			applog(LOG_ERR, "power up failed of chain %s :%s", chain->name, strerror(errno));
			continue;
		}

		cgsleep_ms(3000);

		if (!gpio_set(chain->gpio_reset, false))
		{
			applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
			continue;
		}
		cgsleep_ms(100);

		applog(LOG_WARNING, "Setting chain %d speed to %d", i, opt_clover_chain_speed);

		bool chain_failed = false;
		for (int row=0;row<chain->voltage_levels;row++)
		{
			for (int col=0;col<chain->level_chips && !chain_failed;col++)
			{
				clover_chip_t *chip = &chips[row * chain->level_chips + col];
				applog(LOG_INFO, "setting up chip %s", chip->name);
#ifndef USE_CLOVER_FPGA
				if (!clover_set_pll(chain->spi_fd, chip->id, (int)(chip->device_freq)))
				{
					applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
					chain_failed = true;
					break;
				}
#endif
				if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_SYSTEM, CLOVER_MASK_SYSTEM_SOFT_RESET | CLOVER_MASK_SYSTEM_PLL_OUTPUT))
				{
					applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
					chain_failed = true;
					break;
				}

				if (!clover_set_difficulty(chain->spi_fd, chip->id, chip->device_diff))
				{
					applog(LOG_WARNING, "chip %s set difficulty failed, ignored", chip->name);
					chain_failed = true;
					break;
				}

				if (!clover_enable_sensors(chain->spi_fd, chip->id, CLOVER_SENSORS_TEMP|CLOVER_SENSORS_VOLTAGE, true))
				{
					applog(LOG_WARNING, "chip %s enable sensors failed, ignored", chip->name);
					chain_failed = true;
					break;
				}
				if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_NTIME, opt_clover_ntime_offset))
				{
					applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
					chain_failed = true;
					break;
				}

				cgsleep_ms(1);

				if (!opt_clover_update_eeprom)
				{
					chip->temp_offset = (int)eeprom.temp_offsets[row * chain->level_chips + col] + 200;
				}
				else
				{
					float temp;
					if (!clover_get_temp(chain->spi_fd, chip->id, &temp, board_temp, 4))
					{
						applog(LOG_WARNING, "calibration of temp sensor failed, use defaut value %d", CLOVER10_DEFAULT_TEMP_OFFSET);
						chip->temp_offset = CLOVER10_DEFAULT_TEMP_OFFSET;
					}
					else
					{
						chip->temp_offset = temp;
					}
					eeprom.temp_offsets[row * chain->level_chips + col] = chip->temp_offset - 200;
				}

				if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
				{
					applog(LOG_WARNING, "chip %s get voltage failed, ignored", chip->name);
					chain_failed = true;
					break;
				}

	//			applog(LOG_WARNING, "chip %s voltage %.4f", chip->name, chip->voltage);
	//			float thv = opt_clover_level_voltage_start_mv / 1000.0 * 1.08;
	//			if (chip->voltage > thv)
	//			{
	//				clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK0, 0x1);
	//				applog(LOG_WARNING, "chip %s voltage %.4f over %.4f, open 1 quad-core to lower the voltage", chip->name, chip->voltage, thv);
	//
	//				cgsleep_ms(10);
	//
	//				if (clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
	//				{
	//					applog(LOG_WARNING, "chip %s new voltage %.4f", chip->name, chip->voltage);
	//				}
	//			}

				chip->enabled = true;
				applog(LOG_WARNING, "setup finished:%s.%d", chain->name, chip->id);
				cgsleep_ms(10);
			}
		}
		
		if (chain_failed)
		{
			applog(LOG_ERR, "chain %s failed, skipped", chain->name);
			gpio_set(chain->gpio_reset, true);
			chain->power->enable(chain->power, false);

			applog(LOG_ERR, "current voltages:");
			for (int i=0;i<chain->chip_count/3;i++)
			{
				applog(LOG_ERR, "%.0f\t%.0f\t%.0f",
						chain->chips[i*3 + 0].voltage * 1000,
						chain->chips[i*3 + 1].voltage * 1000,
						chain->chips[i*3 + 2].voltage * 1000);
			}
			continue;
		}

		chain->enabled = true;
		if (opt_clover_update_eeprom)
		{
			eeprom_write(chain, &eeprom);
		}
	}

	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

		if (chain->enabled)
		{
			//add to fanctrl
			chain->fan->chains[chain->fan->chains_count++] = chain;
			PID_SetMode(&chain->fan->pid, PID_Mode_Automatic);	//can be called repeatedly
			//create cgpu for the chip
			struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
			cgpu->drv = &clover10_drv;
			cgpu->name = chain->name;
			cgpu->threads = 1;
			cgpu->device_data = chain;
			add_cgpu(cgpu);
		}
	}

	return;
}

bool clover10_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;

	pthread_mutex_init(&chain->voltage_running_mutex, NULL);

	pthread_create(&chain->voltage_thread, NULL, voltage_thread, chain);
	usleep(3000 * 1000);

//	PID_SetOutputLimits(&chain->voltage_pid, 11000, 14000);

	applog(LOG_WARNING, "[%s]boosting power, opening %d quad-cores with interval of %d ms...", chain->name, CLOVER_CORES_PER_CHIP, opt_clover_core_powerup_delay_ms);
	uint64_t mask = 0;
	float voltage = opt_clover_level_voltage_start_mv;
	float step = ((float)opt_clover_level_voltage_start_mv - opt_clover_level_voltage_mv) / CLOVER_CORES_PER_CHIP;
	for (int i = 0;i<CLOVER_CORES_PER_CHIP;i++)
	{
		mask <<= 1 ;
		mask |= 1;

		for (int col=0;col<chain->level_chips;col++)
		{
			for (int row=0;row<chain->voltage_levels;row++)
			{
				int j = row * chain->level_chips + col;
				clover_chip_t *chip = &chain->chips[j];
				if (!chip->enabled)
					continue;

				uint8_t reg_addr;
				uint32_t reg_data;
				if (i < 32)
				{
					reg_addr = CLOVER_REG_CLK0;
					reg_data = mask & 0xffffffff;
				}
				else
				{
					reg_addr = CLOVER_REG_CLK1;
					reg_data = mask >> 32;
				}

				if (!clover_write_register(chain->spi_fd, chip->id, reg_addr, reg_data))
				{
					applog(LOG_WARNING, "[%s.%s] set coresfailed, ignored",chain->name, chip->name);
					continue;
				}
				if (opt_clover_core_powerup_delay_ms > 0)
					cgsleep_ms(opt_clover_core_powerup_delay_ms);
			}
		}
		applog(LOG_WARNING, "[%s] core %d started", chain->name, i);

		voltage -= step;
		chain->voltage_pid.mySetpoint = voltage;

		cgsleep_ms(5);

	}
	cgsleep_ms(1000);

	if (opt_clover_status)
	{
		if (pthread_create(&status_thread, NULL, status_report, chain))
		{
			applog(LOG_ERR, "failed to init status report thread:%s", strerror(errno));
		}
	}

	pthread_create(&chain->tuning_core_thread, NULL, tuning_core, chain);
//	if (!chain->power->set_voltage(chain->power, chain->level_voltage_mv * chain->voltage_levels))
//	{
//		applog(LOG_ERR, "[%s] set voltage failed :%s", chain->name, strerror(errno));
//		return false;
//	}

	zero_stats();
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

	uint8_t j;
	for (j=0; j<chain->chip_count; j++)
	{
		int32_t nonces = 0;
		clover_chip_t *chip = &chain->chips[j];

		if (!chip->enabled)
			continue;

		if (!clover_update_fifo_status(chain->spi_fd, chip->id, &chip->rxfifo, &chip->txfifo))
		{
			applog(LOG_ERR, "update status for chip %s failed", chip->name);
			return 0;
		}
		if (!clover_get_temp(chain->spi_fd, chip->id, &chip->temp, chip->temp_offset, 3))
			applog(LOG_WARNING, "temp sensor failed");

		for (i=0; i<chip->txfifo; i++)
		{
			clover_proto_result_t result;
			if (!clover_read_nonce(chain->spi_fd, chip->id, &result))
			{
				applog(LOG_ERR, "read nonce from chip %s failed", chip->name);
				continue;
			}

			if (cgpu->last_nonce == result.nonce)
			{
				applog(LOG_WARNING, "nonce duplicated[%08x]", result.nonce);
				continue;
			}
			if (result.jobid >= CLOVER10_PENDING_WORKS)
			{
				applog(LOG_ERR, "jobid invalid [%08x]", result.jobid);
				continue;
			}
			if (result.subid >= CLOVER10_VMASK_NUM)
			{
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
				applog(LOG_ERR, "invalid nonce of core id %d from chip %s.%s, nonce:%08x", core_id, chain->name, chip->name, result.nonce);
			}
			else if (!submit_nonce(thr, work, result.nonce))
			{
				applog(LOG_ERR, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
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

				//for tuning chip
				int tail = (chip->tuning_nonce_head + chip->tuning_nonce_length) % CLOVER10_CHIP_TUNING_NONCES;
				cgtime(&chip->tuning_nonces[tail]);

				if (chip->tuning_nonce_length == CLOVER10_CHIP_TUNING_NONCES)
				{
					chip->tuning_nonce_head = (chip->tuning_nonce_head + 1) % CLOVER10_CHIP_TUNING_NONCES;
				}
				else
				{
					chip->tuning_nonce_length++;
				}
				double duration = tdiff(&chip->tuning_nonces[tail], &chip->tuning_nonces[chip->tuning_nonce_head]);
				if (duration > 0)
					chip->tuning_diff1_yield = (chip->tuning_nonce_length - 1) / duration * chip->device_diff;

				//for tuning chain
				tail = (chain->tuning_nonce_head + chain->tuning_nonce_length) % CLOVER10_CHAIN_TUNING_NONCES;
				cgtime(&chain->tuning_nonces[tail]);

				if (chain->tuning_nonce_length == CLOVER10_CHAIN_TUNING_NONCES)
				{
					chain->tuning_nonce_head = (chain->tuning_nonce_head + 1) % CLOVER10_CHAIN_TUNING_NONCES;
				}
				else
				{
					chain->tuning_nonce_length++;
				}
				duration = tdiff(&chain->tuning_nonces[tail], &chain->tuning_nonces[chain->tuning_nonce_head]);
				if (duration > 0)
					chain->tuning_diff1_yield = (chain->tuning_nonce_length - 1) / duration * chip->device_diff;

				//for test
				if ((result.nonce & 0x03ffffff) < 0x2000)
				{
					uint8_t m[32], d[12];
					memcpy(m, work->midstates[result.subid], 32);
					memcpy(d, work->data + 64, 12);

					char *ms = bin2hex(m, sizeof(m));
					char *ds = bin2hex(d, sizeof(d));
					applog(LOG_WARNING, "TestData - {%2d, %d, \"%s\", \"%s\", 0x%08x},", result.nonce >> 26, result.subid, ms, ds, result.nonce);
					free(ms);
					free(ds);
				}
			}
		}
		hashes += ((int64_t)nonces << 32) * chip->device_diff;
	}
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

	while (42)
	{
		//find min rx queue chip
		clover_chip_t *target = NULL;
		for (int i=0;i<chain->chip_count;i++)
		{
			clover_chip_t *chip = &chain->chips[i];
			if (!chip->enabled)
				continue;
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

	tailsprintf(buf, len, "%s %d D%d %dM %.1fC %.0f %.0f %.1f%%",
		chain->name,
		chain->chip_count,
		opt_clover_device_diff,
		opt_clover_device_freq,
		chain->avg_temp,
		chain->avg_voltage,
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
	.zero_stats = clover_zero_stats

};
