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
int opt_clover_device_diff = 1;

// hardware layout
static clover_chip_t g_fpga_chip = {
		.id = 1,
};
static clover_chain_t g_fpga_chain = {
		.name = "fpga",
		.voltage_levels = 1,
		.level_chips = 1,
		.chip_count = 1,
		.spi_bus = 1,
		.spi_cs = 0,
		.i2c_bus = 0,

		.chips = &g_fpga_chip,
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

static bool fpga_setup_chip(clover_chain_t *chain, clover_chip_t *chip)
{
	if (!clover_set_testmode(chain->spi_fd, chip->id, false))
	{
		applog(LOG_WARNING, "chip %s set testmode failed, ignored", chip->name);
		return false;
	}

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

	if (!clover_set_coremask(chain->spi_fd, chip->id, 0xffffffffffffffff))
	{
		applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
		return false;
	}

	if (!clover_soft_reset(chain->spi_fd, chip->id))
	{
		applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
		return false;
	}

	cgsleep_ms(1);

	chip->enabled = true;

	return true;
}

static void fpga_detect(bool hotplug)
{
	if (hotplug)
		return;

	crcInit();
	clover_driver_init(0);
	crlog = _log;

	cgsleep_ms(100);

	clover_chain_t *chain = &g_fpga_chain;

	chain->spi_speed = opt_clover_chain_speed;
	chain->spi_fd = clover_open_spi(chain->spi_bus, chain->spi_cs, chain->spi_speed);
	if (chain->spi_fd == -1)
	{
		applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spi_bus, chain->spi_cs,  strerror(errno));
		return;
	}

	clover_chip_t *chip = &chain->chips[0];
	sprintf(chip->name, "C-%s.%d", chain->name, chip->id);
	chip->device_diff = opt_clover_device_diff;
	chip->device_freq = opt_clover_device_freq;
	chip->flush = true;

	if (!fpga_setup_chip(chain, chip))
		return;

	chain->enabled = true;

	//create cgpu for the chip
	struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
	cgpu->drv = &fpga_drv;
	cgpu->name = chain->name;
	cgpu->threads = 1;
	cgpu->device_data = chain;
	add_cgpu(cgpu);

	return;
}

static int64_t fpga_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;
	static uint8_t subid_table[] = {0, 2, 4, 8};
	static bool f = false;
	int64_t hashes = 0;

	uint8_t i;

	if (cgpu->shutdown)
		return 0;

	if (chain->spi_errors > opt_clover_spi_error_threshold)
	{
		applog(LOG_ERR, "chain %s failed too much (%.0f), disabling.", chain->name, chain->spi_errors);
		chain->enabled = false;
	}

	if (!chain->enabled)
		return -1;

	uint8_t j;
	for (j=0; j<chain->chip_count; j++)
	{
		//long loop, so check shutdown flag
		if (cgpu->shutdown)
			return 0;

		int32_t nonces = 0;
		clover_chip_t *chip = &chain->chips[j];

		if (!chip->enabled)
			continue;

		if (!clover_update_fifo_status(chain->spi_fd, chip->id, &chip->rxfifo, &chip->txfifo))
		{
			applog(LOG_ERR, "update status for chip %s failed", chip->name);
			chip->spi_error++;
			chain->spi_errors += 1;
			continue;
		}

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
			if (!test_nonce_diff(work, result.nonce, chip->device_diff))
			{
				uint64_t *hash64 = (uint64_t *)(work->hash + 24);
				applog(LOG_WARNING, "low diff nonce received from chip %s, got hash (64-bit MSB): [%"PRIX64"], %02x-%02x-%08x-%08x",
						chip->name,
						le64toh(*hash64),
						result.jobid,
						result.subid,
						result.nonce,
						result.ntime);
				clover_dump_work(work);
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

	cgsleep_ms(10);

	return hashes;
}

static void fpga_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;

	tailsprintf(buf, len, "%s %d D%d T%d R%d",
		chain->name,
		chain->chip_count,
		opt_clover_device_diff,
		chain->chips->txfifo,
		chain->chips->rxfifo
		);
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

struct device_drv fpga_drv = {
	.drv_id = DRIVER_fpga,
	.dname = "CFPGA",
	.name = "CFPGA",
	.drv_detect = fpga_detect,
	.hash_work = hash_queued_work,
	.scanwork = fpga_scanwork,
	.queue_full = clover_queue_full,
	.flush_work = clover_flush_work,
	.get_statline_before = fpga_get_statline_before,
	.min_diff = 1,
	.zero_stats = clover_zero_stats,
    .get_api_stats = clover_api_stats,
};
