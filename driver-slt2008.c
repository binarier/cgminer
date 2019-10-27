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
#include "zynq-spi.h"
#include "util.h"
#include "sha2.h"

#include "clover-platform.h"

int opt_clover_spi_speed = CLOVER_SPI_DEFAULT_SPEED;
int opt_clover_chain_speed = CLOVER_SPI_DEFAULT_SPEED;
int opt_clover_ntime_offset = 60;
int opt_clover_update_interval = 60;
int opt_clover_rx_fifo_length = 8;
int opt_clover_device_diff = 4;
int opt_clover_pool_interval_ms = 100;
int opt_clover_device_freq = 500;
float opt_clover_freq_bias = 0;		// greatest freq diff / target freq
bool opt_clover_dump_work = false;
int opt_clover_voltage_levels = 1;
int opt_clover_level_chips = 1;
int opt_clover_level_voltage_mv = 350;
int opt_clover_level_voltage_start_mv = 400;
int opt_clover_core_powerup_delay_ms = 10;
int opt_clover_fan_min = 0;
float opt_clover_target_temp = 70;
int opt_clover_fan_speed_threshold = 100; /* rpm */
char *opt_clover_status = NULL;
int opt_clover_voltage_sample_interval_ms = 200;
bool opt_clover_update_eeprom = false;
float opt_clover_odd_level_adc_bias_mv = 3;
float opt_clover_even_level_adc_bias_mv = 1.2;
bool opt_clover_no_global_tuning = false;
unsigned int opt_clover_closing_core = 150;
float opt_clover_closing_voltage_bias = 0;
uint32_t opt_clover_device_mask = 0xffffffff;
float opt_clover_tuning_factor = 0.995;
int opt_clover_chain_retries = 4;
int opt_clover_chain_retry_interval_s = 3;
int opt_clover_spi_error_threshold = 100;
int opt_yield_sampling_interval_ms = 1000;
int opt_yield_sampling_window = 180;
int opt_clover_startup_freq = 100;

int opt_core_tuning_interval_ms = 500;

bool shot_running_led = false;

char *opt_clover_clk0="0xffffffff";
char *opt_clover_clk1="0x001fffff";

#define PS_GPIO_BASE 906
#define PL_GPIO_BASE (PS_GPIO_BASE + 54)

#define SITE_GPIO_RST		0
#define SITE_GPIO_RST_OUT	1
#define SITE_GPIO_FC		2
#define SITE_GPIO_V18_EN	3
#define SITE_GPIO_ADC_CS	4
#define SITE_GPIO_IO_DIR	5
#define SITE_GPIO_CFG		6
#define SITE_GPIO_CFG_OUT	7
#define SITE_GPIO_SPI_MISO	8
#define SITE_GPIO_SPI_MOSI	9
#define SITE_GPIO_SPI_SCK	10
#define SITE_GPIO_SPI_CS	11
#define SITE_GPIO_RXD		12
#define SITE_GPIO_RXC		13
#define SITE_GPIO_TXC		14
#define SITE_GPIO_TXD		15

#define GPIO_BASE(site) (PS_GPIO_BASE - (site << 4))

// hardware layout
static clover_chain_t clover_chains[] = {
		{
				.name = "1",
				.gpio_base = GPIO_BASE(1),
				.gpio_reset = GPIO_BASE(1) + SITE_GPIO_RST,
				.spi_bus = 0,	.spi_cs = 0, .i2c_bus = 1, .power_addr = 0x58, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "2",
				.gpio_base = GPIO_BASE(2),
				.gpio_reset = GPIO_BASE(2) + SITE_GPIO_RST,
				.spi_bus = 1,	.spi_cs = 0, .i2c_bus = 1, .power_addr = 0x59, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "3",
				.gpio_base = GPIO_BASE(3),
				.gpio_reset = GPIO_BASE(3) + SITE_GPIO_RST,
				.spi_bus = 2,	.spi_cs = 0, .i2c_bus = 1, .power_addr = 0x5a, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "4",
				.gpio_base = GPIO_BASE(4),
				.gpio_reset = GPIO_BASE(4) + SITE_GPIO_RST,
				.spi_bus = 3,	.spi_cs = 0, .i2c_bus = 1, .power_addr = 0x5b, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "5",
				.gpio_base = GPIO_BASE(5),
				.gpio_reset = GPIO_BASE(5) + SITE_GPIO_RST,
				.spi_bus = 4,	.spi_cs = 0, .i2c_bus = 2, .power_addr = 0x5c, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "6",
				.gpio_base = GPIO_BASE(6),
				.gpio_reset = GPIO_BASE(6) + SITE_GPIO_RST,
				.spi_bus = 5,	.spi_cs = 0, .i2c_bus = 2, .power_addr = 0x62, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "7",
				.gpio_base = GPIO_BASE(7),
				.gpio_reset = GPIO_BASE(7) + SITE_GPIO_RST,
				.spi_bus = 6,	.spi_cs = 0, .i2c_bus = 2, .power_addr = 0x64, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
		{
				.name = "8",
				.gpio_base = GPIO_BASE(8),
				.gpio_reset = GPIO_BASE(8) + SITE_GPIO_RST,
				.spi_bus = 7,	.spi_cs = 0, .i2c_bus = 2, .power_addr = 0x69, .power_channel = 0,
				.voltage_levels = 1, .level_chips = 1,
		},
};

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

void drain_spi(clover_chain_t *chain)
{
	zynq_spi_t *zynq_ctrl = SPICTL(chain->spi_bus);
	uint8_t cnt = (zynq_ctrl->fifo >> 8) & 0x7f;
	for (int i=0;i < cnt; i++)
	{
		crlog(LOG_WARNING, "dummy:%08x", zynq_ctrl->rx);
	}
}

static bool powerup(clover_chain_t *chain, int voltage_mv)
{
	return 	gpio_set(chain->gpio_reset, true) &&
			chain->power->enable(chain->power, true) &&
			chain->power->set_voltage(chain->power, voltage_mv) &&
			gpio_set(chain->gpio_base + SITE_GPIO_V18_EN, true) &&
			gpio_set(chain->gpio_reset, false);
}

static bool powerdown(clover_chain_t *chain)
{
	return gpio_set(chain->gpio_reset, true) &&
			gpio_set(chain->gpio_base + SITE_GPIO_V18_EN, false) &&
			chain->power->enable(chain->power, false);
}

static void slt2008_detect(bool hotplug)
{
	if (hotplug)
		return;

	crcInit();
	clover_driver_init(0);
	crlog = _log;

	crlog(LOG_WARNING, "SLT2008 detect device");

	//power setup
	for (int i = 0; i<COUNTOF(clover_chains); i++)
	{
		clover_chain_t *chain = &clover_chains[i];

		zynq_spi_t *zynq_ctrl = SPICTL(chain->spi_bus);
		zynq_ctrl->sys &= ~CLOVER_ZYNQ_SYS_IODIR;
		zynq_ctrl->sys &= ~CLOVER_ZYNQ_SYS_GPIO;

		if (!gpio_init_output(chain->gpio_base + SITE_GPIO_RST, true, true)||
			!gpio_init_input(chain->gpio_base + SITE_GPIO_RST_OUT,	true)||
			!gpio_init_output(chain->gpio_base + SITE_GPIO_FC, false, true)||
			!gpio_init_output(chain->gpio_base + SITE_GPIO_V18_EN, false, false)||
			!gpio_init_output(chain->gpio_base + SITE_GPIO_CFG, false, false)||
			!gpio_init_output(chain->gpio_base + SITE_GPIO_IO_DIR, false, false))
		{
			applog(LOG_ERR, "chain %s gpio init failed", chain->name);
			goto fail;
		}

		chain->power = power_init_tps53681(chain->i2c_bus, chain->power_addr, 0, NULL);

		if (!chain->power)
		{
			applog(LOG_ERR, "chain %s power init failed", chain->name);
			goto fail;
		}
		drain_spi(chain);
	}

	// setup chains, enabled chain at the end
	if (!clover_setup_chains(clover_chains, COUNTOF(clover_chains)))
		goto fail;

	for (int i = 0; i<COUNTOF(clover_chains); i++)
	{
		clover_chain_t *chain = &clover_chains[i];

		if (!chain->enabled)
			continue;


		if (!powerup(chain, opt_clover_level_voltage_mv))
		{
			applog(LOG_ERR, "chain %s power up failed", chain->name);
			chain->enabled = false;
			continue;
		}

		chain->board_temp = 24;

		drain_spi(chain);

		chain->enabled = clover_bringup_chain(chain, opt_clover_startup_freq, opt_clover_level_voltage_mv * 2, true);	//no threshold needed

		if (!chain->enabled)
		{
			powerdown(chain);
			applog(LOG_ERR, "chain %s failed, closing", chain->name);
		}
		else
		{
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

	fail:
	applog(LOG_ERR, "init failed, exiting");
	for (int i = 0; i<COUNTOF(clover_chains); i++)
	{
		clover_chain_t *chain = &clover_chains[i];

		if (chain->power)
		{
			powerdown(chain);
		}
	}
	return;
}

bool slt2008_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;

	uint32_t clk0 = strtoul(opt_clover_clk0, NULL, 0);
	uint32_t clk1 = strtoul(opt_clover_clk1, NULL, 0);
//	uint64_t opt_clks = (uint64_t)clk1 << 32 | clk0;
//
	for (int i=0;i<chain->chip_count;i++)
	{
		clover_chip_t *chip = &chain->chips[i];

		applog(LOG_WARNING, "use clk0 mask %08X, clk1 mask %08X", clk0, clk1);
//
//		uint32_t mask0 = 0;
//		uint32_t mask1 = 0;
//		for (int j=0;j<CLOVER_CORES_PER_CHIP;j++)
//		{
//			clover_enable_core(chain->spi_fd, chip->id, j, (opt_clks >> j) & 1);
//			usleep(20 * 1000);
//			crlog(LOG_WARNING, "core %d opened", j);
//		}
		clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK0, clk0);
		clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK1, clk1);

		int pll = 1;
		for (int freq = opt_clover_startup_freq; freq < chip->device_freq; freq += 20)
		{
			if (!clover_set_pll_n(chain->spi_fd, chip->id, pll, freq))
			{
				applog(LOG_ERR, "set pll %d to %dM failed", pll, freq);
				return false;
			}
			if (!clover_switch_pll(chain->spi_fd, chip->id, pll))
			{
				applog(LOG_ERR, "switch pll %d failed", pll);
				return false;
			}
			applog(LOG_ERR, "set pll %d to %dM", pll, freq);

			cgsleep_ms(1);
			pll = 1 - pll;
		}

		if (!clover_set_pll_n(chain->spi_fd, chip->id, pll, chip->device_freq))
		{
			applog(LOG_ERR, "set pll %d to %dM failed", pll, chip->device_freq);
			return false;
		}
		if (!clover_switch_pll(chain->spi_fd, chip->id, pll))
		{
			applog(LOG_ERR, "switch pll %d failed", pll);
			return false;
		}
	}



	cgtime(&chain->init_time);
	return true;
}

static int64_t slt2008_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;
	static uint8_t subid_table[] = {0, 2, 4, 8};
	static bool f = false;
	int64_t hashes = 0;
	applog(LOG_INFO, "SLT2008 %s running scanwork", chain->name);

	uint8_t i;

	if (cgpu->shutdown)
		return 0;

	if (chain->spi_errors > opt_clover_spi_error_threshold)
	{
		applog(LOG_ERR, "chain %s failed too much (%d), disabling.", chain->name, chain->spi_errors);
		chain->enabled = false;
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
				applog(LOG_WARNING, "invalid nonce of core id %d from chip %s.%s, nonce:%08x", core_id, chain->name, chip->name, result.nonce);
			}
			else if (!submit_nonce(thr, work, result.nonce))
			{
				applog(LOG_WARNING, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
				chip->name,
				result.jobid,
				result.subid,
				result.nonce,
				result.ntime);
				chip->core_status[core_id] = 'X';
			}
			else
			{
				applog(LOG_WARNING, "Submitted result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.jobid, result.subid, result.nonce, result.ntime, (int)share_diff(work), work->job_id);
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

static void clover10_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;

	tailsprintf(buf, len, "%s %d D%d %dM %dmV %.1fC T%dR%d %d %d",
		chain->name,
		chain->chip_count,
		opt_clover_device_diff,
		opt_clover_device_freq,
		opt_clover_level_voltage_mv,
		chain->avg_temp,
		chain->chips[0].txfifo,
		chain->chips[0].rxfifo,
		chain->chips[0].temp_offset,
		(int)(chain->chips[0].voltage * 1000)
		);
}

static void slt2008_thread_shutdown(struct thr_info *thr)
{
    if ((thr != NULL) && (thr->cgpu != NULL)) {
    	clover_chain_t *chain = thr->cgpu->device_data;
    	chain->enabled = false;
        applog(LOG_WARNING, "chain %s: power down", chain->name);
        //delay for the threads
        cgsleep_ms(600);
		gpio_set(chain->gpio_base + SITE_GPIO_V18_EN, false);
		gpio_set(chain->gpio_reset, true);
		chain->power->enable(chain->power, false);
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

    return root;
}

struct device_drv clover10_drv = {
	.drv_id = DRIVER_slt2008,
	.dname = "SLT2008",
	.name = "SLT2008",
	.drv_detect = slt2008_detect,
	.thread_init = slt2008_thread_init,
	.hash_work = hash_queued_work,
	.scanwork = slt2008_scanwork,
	.queue_full = clover_queue_full,
	.flush_work = clover_flush_work,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
	.thread_shutdown = slt2008_thread_shutdown,
	.zero_stats = clover_zero_stats,
    .get_api_stats = clover_api_stats
};
