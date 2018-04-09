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
#include "libclover.h"
#include "driver-clover10.h"

clover_nonce2_ctx_t *g_clover_ctx;

pthread_mutex_t spi0mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t spi1mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t spi2mutex = PTHREAD_MUTEX_INITIALIZER;
int opt_clover_spi_speed = CLOVER10_SPI_DEFAULT_SPEED;
int opt_clover_chain_speed = CLOVER10_SPI_DEFAULT_SPEED * 2;
bool  opt_clover_fake_pow = false;
int opt_clover_ntime_offset = 60;
int opt_clover_update_interval = 60;
int opt_clover_rx_fifo_length = 8;
int opt_clover_chips_per_chain = 63;
int opt_clover_device_diff = 2;
int opt_clover_pool_interval_ms = 100;
int opt_clover_device_freq = 100;

clover_chain_t clover10_chains[] = {
		{
				.name = "0",
				.chips = 0,	//use opt_clover_chips_per_chain
				.reset_gpio = 102,//PD6 3*32 + 6
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = &spi0mutex,
		},
		{
				.name = "1",
				.chips = 0,	//use opt_clover_chips_per_chain
				.reset_gpio = 103,//PD7 3*32 + 7
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = &spi1mutex,
		},
		{
				.name = "2",
				.chips = 0,	//use opt_clover_chips_per_chain
				.reset_gpio = 104,//PD8 3*32 + 8
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = &spi2mutex,
		},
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
static void dumpwork2(clover_work_t *cwork)
{
        // if (opt_hfr_dump_work)
        {
                char *m1 = bin2hex(cwork->midstate_a, 32);
                char *m2 = bin2hex(cwork->midstate_b, 32);
                char *data = bin2hex(cwork->data, 12);
                applog(LOG_WARNING, "SendDump - [%s][%s][%s]", m1, m2, data);
                free(m1);
                free(m2);
                free(data);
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

	pthread_mutex_lock(chip->chain->spimutex);
	int spi_result = spi_transfer(chip->chain->spi_ctx, tx_buf, rx_buf, length);
	pthread_mutex_unlock(chip->chain->spimutex);

	if (!spi_result)
	{
		applog(LOG_ERR, "SPI transfer failed:%s", strerror(errno));
		return false;
	}

	dumpbin(LOG_DEBUG, "SPI Recv:", rx_buf, length);

	int i=sizeof(cmd_prem) + /* id */ + 1 + sizeof(cmd) + req_size + sizeof(crc);
	while (!rx_buf[i] && i < length)
		i++;
	if (i >= length)
		return false;

	//ack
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

static bool send_work(clover_chip_t *chip, clover_work_t *cwork, bool flush)
{
	uint8_t data[76];
	memcpy(data, cwork->midstate_a, 32);
	memcpy(data + 32, cwork->midstate_b, 32);
	memcpy(data + 64, cwork->data, 12);
	//dumpbin(LOG_DEBUG, "sending work:", data, sizeof(data));
	dumpwork2(cwork);

	uint8_t cmd = CMD_WRITE_WORK;
	if (flush)
	{
		cmd = CMD_WRITE_WORK_WITH_FLUSH;
		applog(LOG_WARNING, "Sending flush work");
	}
	if (!command_transfer(chip, cmd, data, sizeof(data), 0, NULL))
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
	result->ntime = *((uint32_t *)(resp + 6));

	return true;
}


static void clover_midstate(unsigned char *work_data, uint8_t *merkle_root, uint8_t *midstate)
{
	unsigned char buf[64];
	unsigned char data[64];
	uint32_t *data32 = (uint32_t *)data;
	sha256_ctx ctx;

	memcpy(buf, work_data, 64);
	memcpy(buf + 36, merkle_root, 28);

	flip64(data32, buf);
	sha256_init(&ctx);
	sha256_update(&ctx, data, 64);
	cg_memcpy(midstate, ctx.h, 32);
	endian_flip32(midstate, midstate);
}

sem_t sem_work_queue, sem_queue_room;

pthread_mutex_t work_queue_w_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t work_queue_r_mutex = PTHREAD_MUTEX_INITIALIZER;

clover_work_t g_work_queue[CLOVER10_WORK_QUEUE_LENGTH] = {0};
int g_work_queue_write = 0;
int g_work_queue_read = 0;
bool g_update_work = false;
bool g_update_block = false;
unsigned g_work_block = 0;

static void *clover_work_generator(void *v)
{

	struct work *seed_work = NULL;
	bool update_context = false;
	time_t last_update = 0;
	while (42)
	{
		if (!seed_work)
		{
			seed_work = get_work2();
			update_context = true;
		}
		if (stale_work(seed_work, false))
		{
			applog(LOG_WARNING, "getting seed work");
			struct work * work = get_work2();
			applog(LOG_WARNING, "got seed work");
			if ((work->work_block == seed_work->work_block) &&
				(time(NULL) - last_update < 10))
			{
				if (strcmp(work->job_id, seed_work->job_id))
					applog(LOG_WARNING, "too soon for jobid %s", work->job_id);//different job id
				//else same job id
				else
					applog(LOG_WARNING, "should not be here");
				discard_work(work);
			}
			else
			{
				update_context = true;
				seed_work = work;
				g_work_block = seed_work->work_block;
			}
			g_update_block = false;
			g_update_work = false;
		}

		struct pool *pool = seed_work->pool;
		if (update_context)
		{
			last_update = time(NULL);
			cg_rlock(&pool->data_lock);

			applog(LOG_WARNING, "new jobid %s, merkle %d", pool->swork.job_id, pool->merkles);
			clover_update_nonce2_ctx(g_clover_ctx, pool->coinbase, pool->coinbase_len, pool->nonce2_offset, pool->n2size, pool->merkles, pool->swork.merkle_bin,
					pool->header_bin, pool->sdiff, pool->nonce1, pool->ntime, pool->swork.job_id, pool->prev_block, pool);
			cg_runlock(&pool->data_lock);
			update_context = false;
		}

		sem_wait(&sem_queue_room);

		clover_work_t *cwork;
		mutex_lock(&work_queue_w_mutex);
		cwork = &g_work_queue[g_work_queue_write];
		g_work_queue_write = (g_work_queue_write + 1) % CLOVER10_WORK_QUEUE_LENGTH;
		mutex_unlock(&work_queue_w_mutex);

		int count = clover_gen_nonce2s(g_clover_ctx, &cwork->nonce2a, &cwork->nonce2b);

		//assert
		clover_gen_merkle_root_by_nonce2(g_clover_ctx, cwork->nonce2a, cwork->merkle_root_a);
		clover_gen_merkle_root_by_nonce2(g_clover_ctx, cwork->nonce2b, cwork->merkle_root_b);
		if (memcmp(cwork->merkle_root_a + 28, cwork->merkle_root_b + 28, 4))
			applog(LOG_ERR, "merkle root mismatch!");

		clover_midstate(seed_work->data, cwork->merkle_root_a, cwork->midstate_a);
		clover_midstate(seed_work->data, cwork->merkle_root_b, cwork->midstate_b);

		memcpy(cwork->data, cwork->merkle_root_a + 28, 4);
		memcpy(cwork->data + 4, seed_work->data + 68, 8);
		cwork->seed_work = seed_work;

		cwork->valid = true;

		sem_post(&sem_work_queue);
	}
	return NULL;
}
static bool echofile(const char *filename, const char *content)
{
    int fd = open(filename, O_WRONLY|O_SYNC);
    if (fd == -1)
    {
        applog(LOG_ERR, "file [%s] open failed:%s", filename, strerror(errno));
        return false;
    }
    int len = strlen(content);
    if (write(fd, content, len) != len)
    {
        applog(LOG_ERR, "write file [%s] failed:%s", filename, strerror(errno));
        close(fd);
        return false;
    }
    close(fd);
    return true;
}

static int gpio_init(int gpio, bool active_low, bool init_value)
{
    if (gpio == -1)
        return -1;
    char buf[100];
    //linux gpio fs driver

    sprintf(buf, "/sys/class/gpio/gpio%d", gpio);
    if (access(buf, F_OK))
    {
        //export gpio
        sprintf(buf, "%d\n", gpio);
        if (!echofile("/sys/class/gpio/export", buf))
            return -1;
        cgsleep_ms(100);
    }
    //setup gpio
    sprintf(buf, "/sys/class/gpio/gpio%d/active_low", gpio);
    if (!echofile(buf, active_low ? "1" : "0"))
        return -1;
    sprintf(buf, "/sys/class/gpio/gpio%d/direction", gpio);
    if (!echofile(buf, init_value ? "high" : "low"))
        return -1;
    sprintf(buf, "/sys/class/gpio/gpio%d/value", gpio);
    int fd = open(buf, O_WRONLY|O_SYNC);
    if (fd == -1)
    {
        applog(LOG_ERR, "file [%s] open failed:%s", buf, strerror(errno));
        return -1;
    }
    return fd;
}

static void clover10_detect(bool hotplug)
{
	bool found = false;
	int i, j;
	if (hotplug)
		return;

	sem_init(&sem_work_queue, 0, 0);
	sem_init(&sem_queue_room, 0, CLOVER10_WORK_QUEUE_LENGTH);

	crcInit();
	g_clover_ctx = clover_create_nonce2_context((1<<20) * 480 / 4);
	if (!g_clover_ctx)
	{
		applog(LOG_ERR, "clover init failed:%s", strerror(errno));
		return;
	}

	for (i = 0; i<sizeof(clover10_chains) / sizeof(clover_chain_t); i++)
	{
		clover_chain_t *chain = &clover10_chains[i];

		if ((chain->reset_fd = gpio_init(chain->reset_gpio, false, false)) == -1)//default assert reset
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->reset_gpio, chain->name, strerror(errno));
			continue;
		}

		//first set spi to default lowest speed to config chips
		chain->spicfg.speed = CLOVER10_SPI_DEFAULT_SPEED;
		if (!(chain->spi_ctx = spi_init(&chain->spicfg)))
		{
			applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spicfg.bus, chain->spicfg.cs_line,  strerror(errno));
			continue;
		}

		//hard reset
		cgsleep_ms(1000);
		//deassert reset
		if (write(chain->reset_fd, "1", 1) != 1)
		{
			applog(LOG_ERR, "GPIO %d of chain %s reset failed:%s", chain->reset_gpio, chain->name, strerror(errno));
		}

		if (chain->chips == 0)
			chain->chips = opt_clover_chips_per_chain;

		clover_chip_t *chips = calloc(chain->chips, sizeof(clover_chip_t));

		for (j=chain->chips-1; j>=0; j--)
		{
			clover_chip_t *chip = &chips[j];
			chip->id = j + 1;
			chip->device_diff = opt_clover_device_diff;
			chip->device_freq = opt_clover_device_freq;
			chip->chain = chain;
			chip->flush = true;
			sprintf(chip->name, "C10-%d.%d", i, chip->id);
		}

		applog(LOG_INFO, "Setting chain %d speed to %d", i, opt_clover_chain_speed);

		for (j=0;j<chain->chips;j++)
		{
			clover_chip_t *chip = &chips[j];
			applog(LOG_INFO, "setting up chip %s", chip->name);

			if (!set_speed(&chips[j], opt_clover_chain_speed))
			{
				applog(LOG_WARNING, "chip %s set speed failed, ignored", chip->name);
				continue;
			}

			if (!write_register(chip, 0, 0x8))
			{
				applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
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

			chip->enabled = true;

			//create cgpu for the chip
			struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
			cgpu->drv = &clover10_drv;
			cgpu->name = chip->name;
			cgpu->threads = 1;
			cgpu->device_data = chip;
			add_cgpu(cgpu);
			found = true;

			cgsleep_ms(5);
		}

		//at last, set spi speed to specified speed
		if (opt_clover_spi_speed != chain->spicfg.speed)
		{
			spi_exit(chain->spi_ctx);

			chain->spicfg.speed = opt_clover_spi_speed;
			if (!(chain->spi_ctx = spi_init(&chain->spicfg)))
			{
				applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spicfg.bus, chain->spicfg.cs_line,  strerror(errno));
				continue;
			}
		}
	}
	pthread_t thread;
	pthread_create(&thread, NULL, clover_work_generator, NULL);
	return;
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

static clover_work_t *find_work(clover_chip_t *chip, uint8_t m0, uint8_t m1)
{
	int i;
	for (i=0;i<CLOVER10_PENDING_WORKS;i++)
	{
		clover_work_t *cwork = &chip->works[i];
		if (!cwork->valid)
			continue;
		if ((m0 == cwork->midstate_a[0] && m1 == cwork->midstate_a[1])||
			(m0 == cwork->midstate_b[0] && m1 == cwork->midstate_b[1]))
		{
			return cwork;
		}
	}
	return NULL;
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

		//uint32_t core = result.nonce >> (32 - 7);

		int j;
		clover_work_t *cwork = NULL;

		cwork = find_work(chip, result.midstate0, result.midstate1);
		if (!cwork)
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
			uint32_t *work_ntime = (uint32_t *)(cwork->data + 4);

			struct work *s = copy_work_noffset(cwork->seed_work, result.ntime - be32toh(*work_ntime));
			//decide which nonce2
			if (result.midstate0 == cwork->midstate_a[0] && result.midstate1 == cwork->midstate_a[1])
			{
				//work a
				s->nonce2 = cwork->nonce2a;
				cg_memcpy(s->data + 36, cwork->merkle_root_a, 32);
			}
			else
			{
				//second work
				s->nonce2 = cwork->nonce2b;
				cg_memcpy(s->data + 36, cwork->merkle_root_b, 32);
			}
			cgtime(&chip->last_nonce_time);	//only if the result is correct

			if (!submit_nonce(thr, s, result.nonce))
			{
				dumpwork(s, result.nonce);
				applog(LOG_ERR, "invalid nonce from chip %s , %02x-%02x-%08x-%08x",
				chip->name,
				result.midstate0,
									result.midstate1,
									result.nonce, result.ntime);

			}
			else
			{
				applog(LOG_WARNING, "Submitted result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.midstate0, result.midstate1, result.nonce, result.ntime, (int)share_diff(s), s->job_id);
				nonces++;
			}
			free_work(s);
		}
	}

	if (chip->flush || chip->rxfifo < opt_clover_rx_fifo_length)
	{
		while(42)
		{
			sem_wait(&sem_work_queue);
			mutex_lock(&work_queue_r_mutex);
			clover_work_t * cwork = &g_work_queue[g_work_queue_read];
			g_work_queue_read = (g_work_queue_read + 1) % CLOVER10_WORK_QUEUE_LENGTH;
			mutex_unlock(&work_queue_r_mutex);
			sem_post(&sem_queue_room);

			if (!stale_work(cwork->seed_work, true))
			{
				if (((cwork->midstate_a[0] == cwork->midstate_b[0])&&(cwork->midstate_a[1] == cwork->midstate_b[1]))||
					find_work(chip, cwork->midstate_a[0], cwork->midstate_a[1])||
					find_work(chip, cwork->midstate_b[0], cwork->midstate_b[1]))
				{
					applog(LOG_WARNING, "Duplicated work m0 && m1, discarding.");
					continue;
				}

				cg_memcpy(&chip->works[chip->next_work_index], cwork, sizeof(*cwork));
				chip->next_work_index = (chip->next_work_index + 1) % CLOVER10_PENDING_WORKS;

				if (!send_work(chip, cwork, chip->flush))
				{
					applog(LOG_ERR, "write work to chip %s failed", chip->name);
				}
				chip->flush = false;
				break;
			}
			//else stale, ignore
		}
	}

	cgsleep_ms(10);

	return ((int64_t)nonces << 32) * chip->device_diff;
}
/*
static bool clover10_queue_full(struct cgpu_info *cgpu)
{
	clover_chip_t *chip = cgpu->device_data;
	if (!chip->enabled)
		return true;

	if (chip->rxfifo < opt_clover_rx_fifo_length)
	{
		struct work *work = get_queued(cgpu);

		if (!work)
			return false;
		if (((work->midstate[0] == work->midstate2[0])&&(work->midstate[1] == work->midstate2[1]))||
			find_work(chip, work->midstate[0], work->midstate[1])||
			find_work(chip, work->midstate2[0], work->midstate2[1]))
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

		if (!send_work(chip, work))
		{
			applog(LOG_ERR, "write work to chip %s failed", chip->name);
		}
		chip->rxfifo++;
	}
	//always return true to prevent getting stuck of the flow
	return true;
}
*/
static void clover10_flush_work(struct cgpu_info *cgpu)
{
	clover_chip_t *chip = cgpu->device_data;

	chip->flush = true;	//标记清空队列就可以了
//	chip->rxfifo = 0;	//直接清空队列计数，触发send work
//	g_clover_ctx->context_flush = true;
	applog(LOG_WARNING, "mark flush the queue");
	g_update_block = true;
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

static void clover10_update_work(struct cgpu_info *cgpu)
{
	struct timeval now;
//	if (g_clover_ctx->context_flush)
//		return;
//	cgtime(&now);
//	if (now.tv_sec - g_clover_ctx->job_time.tv_sec > opt_clover_update_interval)
//	{
//		applog(LOG_WARNING, "Signal update work");
////		g_clover_ctx->context_flush = true;
//	}
//	else
//	{
//		applog(LOG_WARNING, "Update work request is too soon to be processed");
//	}

	g_update_work = true;
}

struct device_drv clover10_drv = {
	.drv_id = DRIVER_clover10,
	.dname = "Clover10",
	.name = "Clover10",
	.drv_detect = clover10_detect,

	.hash_work = hash_driver_work,
	.scanwork = clover10_scanwork,
//	.queue_full = clover10_queue_full,
	.flush_work = clover10_flush_work,
	.update_work = clover10_update_work,
	// .thread_shutdown = hfr_shutdown,
	// .thread_init = clover10_thread_init,
	// .identify_device = hfr_identify,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
};
