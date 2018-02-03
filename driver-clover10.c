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

#include "config.h"

#include "logging.h"
#include "miner.h"
#include "spi-context.h"
#include "util.h"

#include "clover-crc.h"
#include "driver-clover10.h"


pthread_mutex_t spi0mutex = PTHREAD_MUTEX_INITIALIZER;
int opt_clover_spi_speed = CLOVER10_SPI_MIN_SPEED;
int opt_clover_chain_speed = 0;
bool  opt_clover_fake_pow = false;
int opt_clover_ntime_offset = 60;
clover_chain_t clover10_chains[] = {
		{
				.name = "0",
				.chips = 1,
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = PTHREAD_MUTEX_INITIALIZER,
		}
};

// -------- Utils  --------------

static void dumpbin(int level, char *prefix, uint8_t *buff, int len)
{
	char *hex = bin2hex(buff, len);
	applog(level, "%s:%s", prefix, hex);
	free(hex);
}

static void dumpwork(struct work *work, uint32_t nonce)
{
/*
		uint8_t data[44];
		memcpy(data, work->midstate, 32);
		memcpy(data + 32, work->data + 64, 12);
		char *send1 = bin2hex(work->midstate, 32);
		char *send2 = bin2hex(work->data + 64, 12);
		applog(LOG_WARNING, "WorkDump - send[%s][%s]", send1, send2);
		free(send1);
		free(send2);
*/
	// if (opt_hfr_dump_work)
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

bool command_transfer(clover_chip_t *chip, uint8_t cmd, uint8_t *data, int req_size, int resp_size, void *result_buf)
{
	static const uint8_t cmd_prem[] = { 0x55, 0xaa, 0x55, 0xaa, 0x5d };
	uint8_t tx_buf[MAX_CMD_LENGTH];
	uint8_t rx_buf[MAX_CMD_LENGTH];

	//zero
	memset(tx_buf, 0, sizeof(tx_buf));
	memset(rx_buf, 0, sizeof(rx_buf));
	uint8_t *buf = tx_buf;

	//header
	memcpy(buf, cmd_prem, sizeof(cmd_prem));
	buf += sizeof(cmd_prem);

	//id, 特殊处理，芯片需要转成lsb格式
	*(buf++) =
		((chip->id >> 7) & (1 << 0)) |
		((chip->id >> 5) & (1 << 1)) |
		((chip->id >> 3) & (1 << 2)) |
		((chip->id >> 1) & (1 << 3)) |
		((chip->id << 1) & (1 << 4)) |
		((chip->id << 3) & (1 << 5)) |
		((chip->id << 5) & (1 << 6)) |
		((chip->id << 7) & (1 << 7));

	//command
	*(buf++) = cmd;

	//command && data
	if (req_size > 0)
	{
		memcpy(buf, data, req_size);
		buf += req_size;
	}

	crc c = crcFast(buf - 1 - req_size, req_size + 1);
	memcpy(buf, &c, sizeof(c));
	buf += sizeof(c);

	//transfer
	int length = sizeof(cmd_prem) + /* id */ + 1 + sizeof(cmd) + req_size + sizeof(crc) + CLOVER10_SPI_DUMMY_MAX + /* ack */ sizeof(cmd) + resp_size;
	if (resp_size > 0)	//crc
		length++;

	dumpbin(LOG_DEBUG, "SPI Send:", tx_buf, length);

	pthread_mutex_lock(&chip->chain->spimutex);
	int spi_result = spi_transfer(chip->chain->spi_ctx, tx_buf, rx_buf, length);
	pthread_mutex_unlock(&chip->chain->spimutex);

	if (!spi_result)
	{
		applog(LOG_ERR, "SPI transfer failed:%s", strerror(errno));
		return false;
	}

	dumpbin(LOG_DEBUG, "SPI Recv:", rx_buf, length);

	int i=sizeof(cmd_prem) + /* id */ + 1 + sizeof(cmd) + req_size + sizeof(crc);
	applog(LOG_DEBUG, "i:%d", i);
	while (!rx_buf[i] && i < length)
		i++;
	if (i >= length)
		return false;

	//ack
	applog(LOG_DEBUG, "rx:%02x, i:%d", rx_buf[i], i);
	if (cmd != rx_buf[i])
	{
		applog(LOG_ERR, "SPI transfer failed, ACK not found:0x%02x", cmd);
		return false;
	}

	if (resp_size > 0)
	{
		memcpy(result_buf, rx_buf + i + 1, resp_size);
		crc result_crc = crcFast(rx_buf + i + 1, resp_size);
		if (result_crc != rx_buf[i + 1 + resp_size])
		{
			applog(LOG_ERR, "SPI transfer failed, result CRC error:0x%02x ==> 0x%02x", result_crc, rx_buf[i + 1 + resp_size]);
			return false;
		}
	}

	return true;
}

static bool write_register(clover_chip_t *chip, uint8_t address, uint32_t data)
{
	uint8_t send_data[5];

	send_data[0] = address;
	*((uint32_t *)(send_data + 1)) = htonl(data);

	applog(LOG_DEBUG, "Writing register [%02x] on chip %s [%08x]", address, chip->name, data);

	if (!command_transfer(chip, CMD_WRITE_REG, send_data, sizeof(send_data), 0, NULL))
	{
		applog(LOG_ERR, "Writing register [%02x] on chip %s [%08x] failed", address, chip->name, data);
		return false;
	}
	return true;
}

bool read_register(clover_chip_t *chip, uint8_t address, uint32_t *data)
{
	uint32_t resp;

	if (!command_transfer(chip, CMD_READ_REG, &address, 1, 4, &resp))
	{
		applog(LOG_ERR, "Read register [%02x] on chip %s failed", address, chip->name);
		return false;
	}

	*data = ntohl(resp);
	applog(LOG_DEBUG, "Read register [%02x] on chip %s [%08x]", address, chip->name, *data);

	return true;
}

static bool set_difficulty(clover_chip_t *chip, uint32_t diff)
{
	if (!write_register(chip, 0x3, 0xfffffffful / diff))
	{
		applog(LOG_ERR, "set chip %s difficulty  failed", chip->name);
		return false;
	}
	applog(LOG_DEBUG, "set chip %s difficulty data to [%08x]", chip->name, diff);
	return true;
}

static bool set_speed(clover_chip_t *chip, int speed)
{
	if (!write_register(chip, 0x2, CLOVER10_XTAL_FREQ/speed  - 1))
	{
		applog(LOG_WARNING, "chip %s set spi speed failed", chip->name);
		return false;
	}
	return true;
}

static bool send_work(clover_chip_t *chip, struct work *work)
{
	uint8_t data[44];
	memcpy(data, work->midstate, 32);
	memcpy(data + 32, work->data + 64, 12);
	//dumpbin(LOG_DEBUG, "sending work:", data, sizeof(data));
	dumpwork(work, 0);

	uint8_t cmd = CMD_WRITE_WORK;
	if (chip->flush)
	{
		cmd = CMD_WRITE_WORK_WITH_FLUSH;
		chip->flush = false;
		applog(LOG_WARNING, "sending flush work");
	}
	if (!command_transfer(chip, CMD_WRITE_WORK, data, sizeof(data), 0, NULL))
	{
		applog(LOG_ERR, "send work to chip %s failed", chip->name);
		return false;
	}
	return true;
}

bool read_nonce(clover_chip_t *chip, clover_result_t *result)
{
	uint8_t resp[10];
	if (!command_transfer(chip, CMD_READ_NONCE, NULL, 0, 10, resp))
	{
		applog(LOG_ERR, "read nonce from chip %s failed", chip->name);
		return false;
	}

	result->midstate0 = resp[0];
	result->midstate1 = resp[1];
	result->nonce = ntohl(*((uint32_t *)(resp + 2)));
	//result->ntime = ntohl(*((uint32_t *)(resp + 6)));
	result->ntime = *((uint32_t *)(resp + 6));

	return true;
}

static void clover10_detect(bool hotplug)
{
	bool found = false;
	int i, j;
	if (hotplug)
		return;

	crcInit();

	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

		//reset spi speed
		chain->spicfg.speed = CLOVER10_SPI_MIN_SPEED;
		chain->spi_ctx = spi_init(&chain->spicfg);
		if (chain->spi_ctx == NULL)
		{
			applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spicfg.bus, chain->spicfg.cs_line,  strerror(errno));
			continue;
		}

		clover_chip_t *chips = calloc(chain->chips, sizeof(clover_chip_t));

		//init chip struct and reset spi speed and set spi speed if needed
		for (j=chain->chips-1; j>=0; j--)
		{
			clover_chip_t *chip = &chips[j];
			chip->id = j + 1;
			chip->device_diff = 1;
			chip->device_freq = 100;
			chip->chain = chain;
			sprintf(chip->name, "C10-%d.%d", i, chip->id);

			set_speed(chip, CLOVER10_SPI_MIN_SPEED);
		}

		//reinit spi if specified higher speed
		if (opt_clover_chain_speed == 0)
			opt_clover_chain_speed = opt_clover_spi_speed;
		applog(LOG_INFO, "Setting chain %d speed to %d", i, opt_clover_chain_speed);
		if (opt_clover_chain_speed > CLOVER10_SPI_MIN_SPEED)
		{
			for (j=0; j<chain->chips; j++)
				set_speed(&chips[j], opt_clover_chain_speed);
		}

		if (opt_clover_spi_speed > CLOVER10_SPI_MIN_SPEED)
		{
			spi_exit(chain->spi_ctx);
			chain->spicfg.speed = opt_clover_spi_speed;
			chain->spi_ctx = spi_init(&chain->spicfg);
		}

		for (j=0;j<chain->chips;j++)
		{
			clover_chip_t *chip = &chips[j];
			applog(LOG_INFO, "setting up chip %s", chip->name);

			if (!write_register(chip, 0, 0x8))
			{
				applog(LOG_WARNING, "chip %s reset failed, ignored", chip->name);
				continue;
			}

			if (!set_difficulty(chip, chip->device_diff))
			{
				applog(LOG_WARNING, "chip %s set difficulty failed, ignored", chip->name);
				continue;
			}

			if (!write_register(chip, 0xd, opt_clover_ntime_offset))
			{
				applog(LOG_WARNING, "chip %s set ntime offset failed, ignored", chip->name);
				continue;
			}

			//create cgpu for the chip
			struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
			cgpu->drv = &clover10_drv;
			cgpu->name = "C10";
			cgpu->threads = 1;
			cgpu->device_data = chip;
			add_cgpu(cgpu);
			found = true;

			cgsleep_ms(5);
		}
	}
	return;
}

bool init_chip(clover_chip_t *chip)
{

	// cgtime(&chip->core_poll_time);

	return true;
}

static void hfr_reinit_device(struct cgpu_info *cgpu)
{
	// struct hfr_chip *chip = cgpu->device_data;
  //
	// if (chip->opt_mock)
	// 	return;
  //
	// stop_device(chip);
  //
	// chip->enabled = init_device(chip);
  //
	// //try increase the voltage
	// while (opt_alps_tweak_enable && !chip->enabled && chip->opt_voltage < opt_alps_tweak_end_voltage)
	// {
	// 	applog(LOG_WARNING, "chip %s init failed, increase voltage by %dmV", chip->name, opt_alps_tweak_voltage_step);
	// 	chip->opt_voltage += opt_alps_tweak_voltage_step;
	// 	chip->api_unstable_restart = true;
	// 	chip->enabled = init_device(chip);
	// }
  //
	// if (!chip->enabled)
	// 	cgpu->deven = DEV_DISABLED;
}

static bool clover10_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chip_t *chip = cgpu->device_data;

	chip->enabled = init_chip(chip);

	if (!chip->enabled)
		cgpu->deven = DEV_DISABLED;

	return chip->enabled;
}

static bool update_status(clover_chip_t *chip)
{
	uint32_t status;
	if (!read_register(chip, 0x4, &status))
		return false;
	chip->rxfifo = status & 0xff;
	chip->txfifo = (status >> 8) & 0xf;
	if (chip->rxfifo < 4)
		applog(LOG_WARNING, "chip %s low rxfifo : %d", chip->name, chip->rxfifo);
	return true;
}

static int64_t clover10_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	clover_chip_t *chip = cgpu->device_data;
	int32_t nonces = 0;

	applog(LOG_INFO, "Clover10 %s running scanwork", chip->name);

	uint8_t i;

	if (!chip->enabled)
		return 0;

	//process auto restart
	struct timeval now;
	cgtime(&now);

//	cgsleep_ms(100);

	if (!update_status(chip))
	{
		applog(LOG_ERR, "update status for chip %s failed", chip->name);
		return 0;
	}

	for (i=0; i<chip->txfifo; i++)
	{
		clover_result_t result;
		if (!read_nonce(chip, &result))
		{
			applog(LOG_ERR, "read nonce from chip %s failed", chip->name);
			continue;
		}

		if (cgpu->last_nonce == result.nonce)
		{
			applog(LOG_WARNING, "nonce duplicated[%08x]", result.nonce);
			continue;
		}

		cgpu->last_nonce = result.nonce;

		uint32_t core = result.nonce >> (32 - 7);

		int j;
		//从last_work_id向前搜索
		int work_id = chip->last_work_id;
		bool nonce_valid = false;
		struct work *work = NULL;
		for (j=0; j< CLOVER10_PENDING_WORKS; j++)
		{
			if (chip->works[work_id] && chip->works[work_id]->midstate[0] == result.midstate0 && chip->works[work_id]->midstate[1] == result.midstate1)
			{
				work = chip->works[work_id];
				if (test_nonce_ntime_diff1(work, result.nonce, result.ntime))
				{
					nonce_valid = true;
					submit_tested_work(thr, work);
					cgtime(&chip->last_nonce_time);	//only if the result is correct
					chip->stat_ok_result++;

					chip->core_results[core]++;
				dumpwork(work, result.nonce);
					applog(LOG_WARNING, "Submitting result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.midstate0, result.midstate1, result.nonce, result.ntime, (int)share_diff(work), work->job_id);
					nonces++;
				}
				else
				{                               
				dumpwork(work, result.nonce);
					applog(LOG_ERR, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
					chip->name, 
					result.midstate0,
                                        result.midstate1,
                                        result.nonce, result.ntime);
				}                                       

				//可能只是midstate前两字节重复，继续搜
			}
			work_id--;
			if (work_id < 0)
				work_id += CLOVER10_PENDING_WORKS;
		}

		if (!nonce_valid)
		{
			chip->core_errors[core]++;
			applog(LOG_ERR, "%s from chip %s core %d, discarded [%d]. %02x-%02x-%08x-%08x",
					(work == NULL ? "work not found" : "invalid nonce"),
					chip->name,
					core,
					chip->core_errors[core],
					result.midstate0,
					result.midstate1,
					result.nonce,
					result.ntime);

			//stat
			if (work == NULL)
				chip->stat_err_not_found++;
			else
				chip->stat_err_invalid++;
		}
	}

	return ((int64_t)nonces << 32) * chip->device_diff;
}

static void reg_and_send(clover_chip_t* chip, struct cgpu_info* cgpu, struct work* work) {
	if (chip->works[chip->last_work_id]) {
		if (chip->works[chip->last_work_id]->couple_work)
		{
			work_completed(cgpu, chip->works[chip->last_work_id]);
		}
		else
		{
			free(chip->works[chip->last_work_id]);
		}
		chip->works[chip->last_work_id] = NULL;
	}
	if (!send_work(chip, work)) {
		applog(LOG_ERR, "write work to chip %s failed", chip->name);
	} else {
		chip->works[chip->last_work_id] = work;
		chip->last_work_id = (chip->last_work_id + 1) % CLOVER10_PENDING_WORKS;
	}
	//always decrease avail to prevent stuck with one sick chip
	chip->rxfifo++;
}

static bool clover10_queue_full(struct cgpu_info *cgpu)
{
	char data[44];
	clover_chip_t *chip = cgpu->device_data;
	if (!chip->enabled)
		return true;

	if (chip->rxfifo <= 14)
	{
		struct work *work = get_queued(cgpu);

		if (!work)
			return false;

		reg_and_send(chip, cgpu, work);
		reg_and_send(chip, cgpu, work->couple_work);
		return false;
	}
	return true;
}

static void clover10_flush_work(struct cgpu_info *cgpu)
{
	clover_chip_t *chip = cgpu->device_data;

	chip->flush = true;	//标记清空队列就可以了
	chip->rxfifo = 0;	//直接清空队列计数，触发send work
	applog(LOG_WARNING, "mark flush the queue");

}

static void clover10_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	clover_chip_t *chip = cgpu->device_data;

	tailsprintf(buf, len, "%s D%d R%d %dM",
		chip->name,
		chip->device_diff,
		chip->rxfifo,
		chip->device_freq
		);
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
	// .thread_shutdown = hfr_shutdown,
	.thread_init = clover10_thread_init,
	.reinit_device = hfr_reinit_device,
	// .identify_device = hfr_identify,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
};
