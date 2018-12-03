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

#include "config.h"

#include "logging.h"
#include "miner.h"
#include "spi-context.h"
#include "util.h"
#include "sha2.h"

#include "clover-crc.h"
#include "driver-clover10.h"

#include "driver.h"

pthread_mutex_t spi0mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t spi1mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t spi2mutex = PTHREAD_MUTEX_INITIALIZER;
int opt_clover_spi_speed = CLOVER10_SPI_DEFAULT_SPEED;
int opt_clover_chain_speed = CLOVER10_SPI_DEFAULT_SPEED;
bool  opt_clover_fake_pow = false;
int opt_clover_ntime_offset = 60;
int opt_clover_update_interval = 60;
int opt_clover_rx_fifo_length = 8;
int opt_clover_chips_per_chain = 63;
int opt_clover_device_diff = 2;
int opt_clover_pool_interval_ms = 100;
int opt_clover_device_freq = 100;
bool opt_clover_dump_work = true;
clover_chain_t clover10_chains[] = {
		{
				.name = "0",
				.chip_count = 0,
				.gpio_reset = 75,//PC11 2*32 + 11
				.gpio_cs = 70,//PC6
				.spi_bus = 0,
				.spi_cs = 0,
				.spimutex = &spi0mutex,
		},
/*		{
				.name = "1",
				.chip_count = 1,
				.gpio_reset = 74,//PC10 2*32 + 10
				.gpio_cs = 68,//PC4
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = &spi0mutex,
				.freq_fine_rates = {1, 1, 1, 1, 1, 1, 1, 1, 1},
		}
*/
};

static bool setvid(uint8_t id)
{
	uint8_t buf[5];	
    buf[0] = 0xaa;
    buf[1] = 0x2;
    buf[2] = 0x1;
    buf[3] = id;
    buf[4] = (~(buf[1]+buf[2]+buf[3]))+1;

	char *filename = "/dev/ttyS3";
    int fd = open(filename, O_WRONLY|O_SYNC);
    if (fd == -1)
    {
        applog(LOG_ERR, "file [%s] open failed:%s", filename, strerror(errno));
        return false;
    }
    int len = sizeof(buf);
    if (write(fd, buf, len) != len)
    {
        applog(LOG_ERR, "write file [%s] failed:%s", filename, strerror(errno));
        close(fd);
        return false;
    }
    close(fd);
    return true;
}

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

static void dumpwork(struct work *work, uint32_t nonce)
{
	if (opt_clover_dump_work)
	{
		uint8_t data[44];
		memcpy(data, work->midstate, 32);
		memcpy(data + 32, work->data + 64, 12);

		char *send = bin2hex(data, sizeof(data));
		char *hash = bin2hex(work->hash, sizeof(work->hash));
		applog(LOG_WARNING, "WorkDump - data[%s] nonce[%08x] hash[%s] diff[%d]", send, nonce, hash, (int)share_diff(work));
		free(hash);
		free(send);
	}
}

static void clover10_detect(bool hotplug)
{
	bool found = false;
	int i, j;
	if (hotplug)
		return;

	clover_driver_init(0);
	crlog = _log;
	
	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];
		
		if (!gpio_init_output(chain->gpio_reset, true, false))//default assert reset
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_reset, chain->name, strerror(errno));
			continue;
		}

        if (chain->spimutex && chain->gpio_cs)
        {
                if (!gpio_init_output(chain->gpio_cs, true, false))
                {
                        applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_cs, chain->name, strerror(errno));
                        continue;
                }
                gpio_set(chain->gpio_cs, false);
        }

		if (chain->gpio_plug && !gpio_init_input(chain->gpio_plug))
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
		if (!chain->spi_fd)
		{
			applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spi_bus, chain->spi_cs,  strerror(errno));
			continue;
		}

		//hard reset
		if (!gpio_set(chain->gpio_reset, true))
			continue;
		cgsleep_ms(300);
		//deassert reset
		if (!gpio_set(chain->gpio_reset, false))
			continue;

		if (chain->chip_count == 0)
			chain->chip_count = opt_clover_chips_per_chain;

		clover_chip_t *chips = calloc(chain->chip_count, sizeof(clover_chip_t));
		chain->chips = chips;
		for (j=chain->chip_count-1; j>=0; j--)
		{
			clover_chip_t *chip = &chips[j];
			chip->id = j + 1;
			chip->device_diff = opt_clover_device_diff;
			chip->device_freq = opt_clover_device_freq;
			chip->flush = true;
			sprintf(chip->name, "C10-%d.%d", i, chip->id);
		}

		applog(LOG_WARNING, "Setting chain %d speed to %d", i, opt_clover_chain_speed);

		bool chain_failed = false;
		for (j=0;j<chain->chip_count;j++)
		{	
			clover_chip_t *chip = &chips[j];
			applog(LOG_INFO, "setting up chip %s", chip->name);

			if (!clover_set_pll(chain->spi_fd, chip->id, chip->device_freq))
			{
				applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
				chain_failed = true;
				break;
			}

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

			if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_NTIME, opt_clover_ntime_offset))
			{
				applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
				chain_failed = true;
				break;
			}

			chip->enabled = true;
			applog(LOG_ERR, "setup %d", j);
		}
		
		if (chain_failed)
		{
			applog(LOG_ERR, "chain %s failed, skipped", chain->name);
			gpio_set(chain->gpio_reset, true);
			continue;
		}

		int delay = 10;
		applog(LOG_WARNING, "boosting power, opening %d dual-cores with interval of %d ms...", CLOVER10_CORES_PER_CHIP, delay);
		uint64_t mask = 0;
		setvid(128);
		for (int i = 0;i<CLOVER10_CORES_PER_CHIP;i++)
		{
			mask <<= 1 ;
			mask |= 1;
			for (j=0;j<chain->chip_count;j++)
			{
				clover_chip_t *chip = &chips[j];
				if (!chip->enabled)
					continue;
				
				if (!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK0, mask & 0xffffffff)||
					!clover_write_register(chain->spi_fd, chip->id, CLOVER_REG_CLK1, (uint32_t)((mask >> 32 )&0xffffffff)))
				{
					applog(LOG_WARNING, "chip %s set coresfailed, ignored", chip->name);
					continue;
				}
				cgsleep_ms(delay);
			}
			applog(LOG_WARNING, "core %d", i);
		}
		cgsleep_ms(2000);
		int newvid = 200;
		applog(LOG_WARNING, "setting vid %d", newvid);
		setvid(newvid);

		//create cgpu for the chip
		struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
		cgpu->drv = &clover10_drv;
		cgpu->name = chain->name;
		cgpu->threads = 1;
		cgpu->device_data = chain;
		add_cgpu(cgpu);
		found = true;
	}
	return;
}

static struct work *find_work(clover_chip_t *chip, uint8_t m0, uint8_t m1, uint16_t *micro_job_id)
{
	int i;
	for (i=0;i<CLOVER10_PENDING_WORKS;i++)
	{
		struct work *work = chip->works[i];
		if (!work)
			continue;
		if (micro_job_id)
			*micro_job_id = 0;
		if (m0 == work->midstate[0] && m1 == work->midstate[1])
			return work;
		if (micro_job_id)
			*micro_job_id = 2;
		if (m0 == work->midstate1[0] && m1 == work->midstate1[1])
			return work;
/*
		*micro_job_id = 4;
		if (m0 == work->midstate2[0] && m1 == work->midstate2[1])
			return work;
		*micro_job_id = 8;
		if (m0 == work->midstate3[0] && m1 == work->midstate3[1])
			return work;
*/
	}
	return NULL;
}

static int64_t clover10_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chain_t *chain = cgpu->device_data;
	int32_t nonces = 0;
	int64_t hashes = 0;
	applog(LOG_INFO, "Clover10 %s running scanwork", chain->name);

	uint8_t i;

	if (cgpu->shutdown)
		return 0;

	uint8_t chip_id;
	for (chip_id=0;chip_id<chain->chip_count;chip_id++)
	{
		clover_chip_t *chip = &chain->chips[chip_id];

		if (!chip->enabled)
			continue;

		if (!clover_update_fifo_status(chain->spi_fd, chip_id, &chip->rxfifo, &chip->txfifo))
		{
			applog(LOG_ERR, "update status for chip %s failed", chip->name);
			return 0;
		}
		if (chip->rxfifo < opt_clover_rx_fifo_length / 2)
			applog(LOG_WARNING, "chip %s low rxfifo : %d", chip->name, chip->rxfifo);

		for (i=0; i<chip->txfifo; i++)
		{
			clover_result_t result;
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

			int j;
			struct work *work = NULL;
			uint16_t micro_job_id;
			work = find_work(chip, result.midstate0, result.midstate1, &micro_job_id);
			if (!work)
			{
				applog(LOG_ERR, "nonce not found from chip %s , %02x-%02x-%08x-%08x",
				chip->name,
				result.midstate0,
				result.midstate1,
				result.nonce,
				result.ntime);
			}
			else
			{
				struct work *sw = copy_work(work);
				sw->micro_job_id = micro_job_id;
				memcpy(sw->data, &(work->pool->vmask_001[micro_job_id]), 4);
				//uint32_t *work_ntime = (uint32_t *)(work->data + 4);
				set_work_ntime(sw, result.ntime);
				if (!submit_nonce(thr, sw, result.nonce)) {
					dumpwork(sw, result.nonce);
					applog(LOG_ERR, "invalid nonce from chip %s , %02x-%02x-%08x-%08x-%04x",
					chip->name,
					result.midstate0,
					result.midstate1,
					result.nonce,
					result.ntime,
					micro_job_id);
				}
				else
				{
					applog(LOG_WARNING, "Submitted result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.midstate0, result.midstate1, result.nonce, result.ntime, (int)share_diff(sw), sw->job_id);
					nonces++;
				}
				free_work(sw);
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

	uint8_t chip_id;
	for (chip_id=0;chip_id<chain->chip_count;chip_id++)
	{
		clover_chip_t *chip = &chain->chips[chip_id];

		if (!chip->enabled)
			continue;
		if (chip->rxfifo < opt_clover_rx_fifo_length)
		{
			struct work *work = get_queued(cgpu);

			if (!work)
				return false;
			if (((work->midstate[0] == work->midstate1[0])&&(work->midstate[1] == work->midstate1[1]))||
				find_work(chip, work->midstate[0], work->midstate[1], NULL)||
				find_work(chip, work->midstate1[0], work->midstate1[1], NULL))
			{
				applog(LOG_WARNING, "Duplicated work m0 && m1, discarding.");
				work_completed(cgpu, work);
				return false;
			}

			if (chip->works[chip->next_work_index])
			{
				work_completed(cgpu, chip->works[chip->next_work_index]);
			}
			chip->works[chip->next_work_index] = work;
			chip->next_work_index = (chip->next_work_index + 1) % CLOVER10_PENDING_WORKS;

			if (!clover_send_work(chain->spi_fd, chip_id, work->midstate, work->data + 64, chip->flush))
			{
				applog(LOG_ERR, "write work to chip %s failed", chip->name);
			}
			chip->flush = false;
			chip->rxfifo++;
		}
	}
	//always return true to prevent getting stuck of the flow
	return true;
}

static void clover10_flush_work(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	uint8_t chip_id;
	for (chip_id=0;chip_id<chain->chip_count;chip_id++)
	{
		clover_chip_t *chip = &chain->chips[chip_id];

		if (!chip->enabled)
			continue;
		applog(LOG_WARNING, "mark flush the queue");

		chip->flush = true;	//标记清空队列
		chip->rxfifo = 0;	//直接清空队列计数，触发send work
	}
}

static void clover10_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;

	tailsprintf(buf, len, "%s %d D%d %dM",
		chain->name,
		chain->chip_count,
		opt_clover_device_diff,
		opt_clover_device_freq
		);
}

static void clover_thread_shutdown(struct thr_info *thr)
{
    if ((thr != NULL) && (thr->cgpu != NULL)) {
    	clover_chain_t *chain = thr->cgpu->device_data;
        applog(LOG_WARNING, "chain %s: power down", chain->name);
		gpio_set(chain->gpio_reset, true);
    }
}

struct device_drv clover10_drv = {
	.drv_id = DRIVER_clover10,
	.dname = "Clover10",
	.name = "Clover10",
	.drv_detect = clover10_detect,

	.hash_work = hash_queued_work,
	.scanwork = clover10_scanwork,
	.queue_full = clover10_queue_full,
	.flush_work = clover10_flush_work,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
	.thread_shutdown = clover_thread_shutdown

};
