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

clover_pll_t clover10_pll[] =  {
	//freq,p,m,s
{24	,3	 ,192, 	6},
{30	,3	 ,240, 	6},
{40	,3	 ,160, 	5},
{50	,3	 ,200, 	5},
{60	,3	 ,240, 	5},
{70	,3	 ,140, 	4},
{80	,3	 ,160, 	4},
{90	,3	 ,180, 	4},
{100	,3	 ,200, 	4},
{110	,3	 ,220, 	4},
{120	,3	 ,240, 	4},
{130	,3	 ,130, 	3},
{140	,3	 ,140, 	3},
{150	,3	 ,150, 	3},
{160	,3	 ,160, 	3},
{170	,3	 ,170, 	3},
{180	,3	 ,180, 	3},
{190	,3	 ,190, 	3},
{200	,3	 ,200, 	3},
{210	,3	 ,210, 	3},
{220	,3	 ,220, 	3},
{230	,3	 ,230, 	3},
{240	,3	 ,240, 	3},
{250	,3	 ,250, 	3},
{260	,3	 ,260, 	3},
{270	,3	 ,270, 	3},
{280	,3	 ,280, 	3},
{290	,3	 ,145, 	2},
{300	,3	 ,150, 	2},
{310	,3	 ,155, 	2},
{320	,3	 ,160, 	2},
{330	,3	 ,165, 	2},
{340	,3	 ,170, 	2},
{350	,3	 ,175, 	2},
{360	,3	 ,180, 	2},
{370	,3	 ,185, 	2},
{380	,3	 ,190, 	2},
{390	,3	 ,195, 	2},
{400	,3	 ,200, 	2},
{410	,3	 ,205, 	2},
{420	,3	 ,210, 	2},
{430	,3	 ,215, 	2},
{440	,3	 ,220, 	2},
{450	,3	 ,225, 	2},
{460	,3	 ,230, 	2},
{470	,3	 ,235, 	2},
{480	,3	 ,240, 	2},
{490	,3	 ,245, 	2},
{500	,3	 ,250, 	2},
{510	,3	 ,255, 	2},
{520	,3	 ,260, 	2},
{530	,3	 ,265, 	2},
{540	,3	 ,270, 	2},
{550	,3	 ,275, 	2},
{560	,3	 ,280, 	2},
{570	,3	 ,285, 	2},
{580	,3	 ,290, 	2},
{590	,3	 ,295, 	2},
{600	,3	 ,300, 	2},
{610	,3	 , 305 , 	2},
{620	,3	 , 310 , 	2},
{630	,3	 , 315 , 	2},
{640	,3	 , 320 , 	2},
{650	,3	 , 325 , 	2},
{660	,3	 , 330 , 	2},
{670	,3	 , 335 , 	2},
{680	,3	 , 340 , 	2},
{690	,3	 ,172, 	1},
{700	,3	 ,175, 	1},
{710	,3	 ,177, 	1},
{720	,3	 ,180, 	1},
{730	,3	 ,182, 	1},
{740	,3	 ,185, 	1},
{750	,3	 ,187, 	1},
{760	,3	 ,190, 	1},



};

clover_chain_t clover10_chains[] = {
		{
				.name = "0",
				.chip_count = 9,
				.gpio_reset = 75,//PC15 2*32 + 15
				.spicfg = {
						.bus = 0,
						.cs_line = 0,
						.bits = 8,
						.mode = SPI_MODE_3,
				},
				.spimutex = &spi0mutex,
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

static bool set_pll(clover_chip_t *chip, int freq_mhz)
{
	int s,m,p,freq;
	uint64_t fvco;
	freq = freq_mhz * 1000000;
	p = 3;
	for (s=6;s>=0;s--)
	{
		fvco = (uint64_t)freq * (1 << s);
		if (fvco < 2000000000)
			break;
	}
	m = fvco / (CLOVER10_XTAL_FREQ / p);

	uint32_t n;
	applog(LOG_WARNING, "setting chip [%s] pll: p[%d],m[%d],s[%d], result %d Hz", chip->name, p, m, s, CLOVER10_XTAL_FREQ / p * m /(1<<s));
	uint32_t reg = 0;
	reg |= (m & 0x3ff) << 4;
	reg |= (s & 0x7) << 16;
	reg |= (p & 0x3f) << 20;
	reg |= 0x3 << 28;
	
	if (!write_register(chip, 0x1, reg))
	{
		applog(LOG_ERR, "write pll reg failed");
		return false;
	}
	
	if (!read_register(chip, 0, &n))
	{
		applog(LOG_WARNING, "chip %s read pll reg failed, ignored", chip->name);
		return false;
	}
				
	if (!write_register(chip, 0, n | 0x2))
	{
		applog(LOG_WARNING, "chip %s pll reset failed, ignored", chip->name);
		return false;
	}
	cgsleep_ms(10);
	if (!write_register(chip, 0, n & 0xfffffffd))
	{
		applog(LOG_WARNING, "chip %s pll unreset failed, ignored", chip->name);
		return false;
	}

	for (int i=0;i<10;i++)
	{
		cgsleep_ms(10);
	if (!read_register(chip, 1, &n))
	{
		applog(LOG_WARNING, "chip %s poll pll failed, ignored", chip->name);
		return false;
	}
	if (n & 1)
	{
		applog(LOG_WARNING, "chip %s pll %d locked", chip->name, freq_mhz);
		return true;	//locked
	}
	}
	applog(LOG_WARNING, "PLL failed to be locked");
	return false;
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
	uint8_t data[76];
	memcpy(data, work->midstate, 32);
	memcpy(data + 32, work->midstate1, 32);
	memcpy(data + 64, work->data + 64, 12);
	dumpbin(LOG_WARNING, "sending work:", data, sizeof(data));
//	dumpwork2(cwork);

	uint8_t cmd = CMD_WRITE_WORK;
	if (chip->flush)
	{
		cmd = CMD_WRITE_WORK_WITH_FLUSH;
		applog(LOG_WARNING, "Sending flush work");
		chip->flush = false;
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

static bool readfile(const char *filename, char *content)
{
    int fd = open(filename, O_RDONLY|O_SYNC);
    if (fd == -1)
    {
        applog(LOG_ERR, "file [%s] open failed:%s", filename, strerror(errno));
        return false;
    }
    if (read(fd, content, 1) != 1)
    {
        applog(LOG_ERR, "read file [%s] failed:%s", filename, strerror(errno));
        close(fd);
        return false;
    }
    close(fd);
    return true;
}

static bool gpio_init_output(int gpio, bool active_low, bool init_value)
{
    char buf[100];

    if (gpio == -1)
        return false;
    //linux gpio fs driver

    sprintf(buf, "/sys/class/gpio/gpio%d", gpio);
    if (access(buf, F_OK))
    {
        //export gpio
        sprintf(buf, "%d\n", gpio);
        if (!echofile("/sys/class/gpio/export", buf))
            return false;
        cgsleep_ms(100);
    }
    //setup gpio
    sprintf(buf, "/sys/class/gpio/gpio%d/active_low", gpio);
    if (!echofile(buf, active_low ? "1" : "0"))
        return false;
    sprintf(buf, "/sys/class/gpio/gpio%d/direction", gpio);
    if (!echofile(buf, init_value ? "high" : "low"))
        return false;
    return true;
}

static bool gpio_init_input(int gpio)
{
    char buf[100];

    if (gpio == -1)
        return false;
    //linux gpio fs driver

    sprintf(buf, "/sys/class/gpio/gpio%d", gpio);
    if (access(buf, F_OK))
    {
        //export gpio
        sprintf(buf, "%d\n", gpio);
        if (!echofile("/sys/class/gpio/export", buf))
            return false;
        cgsleep_ms(100);
    }
    //setup gpio
    sprintf(buf, "/sys/class/gpio/gpio%d/direction", gpio);
    if (!echofile(buf, "in"))
        return false;
    return true;
}

static bool show_bist(clover_chip_t *chip)
{
	uint32_t cores[4];
	char map[1000] = {0};
	int yield = 0;
	for (int i=0;i<4;i++)
	{
		if (!read_register(chip, 0x10 + i, cores + i))
		{
			return false;
		}
	}

	for (int i=0;i<CLOVER10_CORES_PER_CHIP * 2;i++)
	{
		if (cores[i/32] & (1 << (i%32)))
		{
			map[i]='_';
			yield++;
		}
		else
		{
			map[i]='X';
		}
	}
	applog(LOG_WARNING, "%s:%d Cores:%s\n", chip->name, yield, map);
	return true;
}

static bool gpio_set(int gpio, bool val)
{
    char buf[100];
    sprintf(buf, "/sys/class/gpio/gpio%d/value", gpio);

    return echofile(buf, val ? "1" : "0");
}

static bool gpio_get(int gpio)
{
    char buf[100];
    sprintf(buf, "/sys/class/gpio/gpio%d/value", gpio);

    char c = 0;
    readfile(buf, &c);
    return c == '1' ? true : false;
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

		if (!gpio_init_output(chain->gpio_reset, true, false))//default assert reset
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_reset, chain->name, strerror(errno));
			continue;
		}

/*
		if (!gpio_init_output(chain->gpio_power, false, false))
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_power, chain->name, strerror(errno));
			continue;
		}

		if (!gpio_init_input(chain->gpio_plug))
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_plug, chain->name, strerror(errno));
			continue;
		}

		if (!gpio_get(chain->gpio_plug))
		{
			applog(LOG_WARNING, "chain %d absent, skipping", i);
			continue;
		}
*/
		//first set spi to default lowest speed to config chips
		chain->spicfg.speed = CLOVER10_SPI_DEFAULT_SPEED;
		if (!(chain->spi_ctx = spi_init(&chain->spicfg)))
		{
			applog(LOG_ERR, "SPI %d.%d init failed:%s", chain->spicfg.bus, chain->spicfg.cs_line,  strerror(errno));
			continue;
		}
		if (!gpio_set(chain->gpio_reset, true))
			continue;

/*
		if (!gpio_set(chain->gpio_power, true))
			continue;
*/
		//hard reset
		cgsleep_ms(300);
		//deassert reset
		if (!gpio_set(chain->gpio_reset, false))
			continue;

		if (chain->chip_count == 0)
			chain->chip_count = opt_clover_chips_per_chain;

		clover_chip_t *chips = calloc(chain->chip_count, sizeof(clover_chip_t));

		for (j=chain->chip_count-1; j>=0; j--)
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

                uint64_t mask = 0;
                for (int i = 0;i<CLOVER10_CORES_PER_CHIP;i++)
                {
                        mask <<=1;
			mask |= 1;
                        for (j=0;j<chain->chip_count;j++)
                        {
                                clover_chip_t *chip = &chips[j];

                                if (!write_register(chip, 0x9, mask & 0xffffffff)||
                                        !write_register(chip, 0xa, (uint32_t)((mask >> 32 )&0xffffffff)))
                                {
                                        applog(LOG_WARNING, "chip %s set coresfailed, ignored", chip->name);
                                        continue;
                                }
                        }
                }
		applog(LOG_WARNING, "all cores closed");
		cgsleep_ms(10000);

		for (j=0;j<chain->chip_count;j++)
		{	
			clover_chip_t *chip = &chips[j];
			applog(LOG_INFO, "setting up chip %s", chip->name);

			if (!set_speed(&chips[j], opt_clover_chain_speed))
			{
				applog(LOG_WARNING, "chip %s set speed failed, ignored", chip->name);
				continue;
			}
			if (!set_pll(chip, opt_clover_device_freq))
			{
				applog(LOG_WARNING, "chip %s set pll failed, ignored", chip->name);
				continue;
			}

			if (!write_register(chip, 0, 0x8|0x1))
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
			cgpu->name = chain->name;
			cgpu->threads = 1;
			cgpu->device_data = chip;
			add_cgpu(cgpu);
			found = true;

			cgsleep_ms(5);
		}
		
		int delay = 50;
		applog(LOG_WARNING, "boosting power, opening %d dual-cores with interval of %d ms...", CLOVER10_CORES_PER_CHIP, delay);
		mask = 0;
		mask = ~mask;
		for (int i = 0;i<CLOVER10_CORES_PER_CHIP;i++)
		{
			mask <<=1 ;
			for (j=0;j<chain->chip_count;j++)
			{
				clover_chip_t *chip = &chips[j];
				if (!chip->enabled)
					continue;
				
				if (!write_register(chip, 0x9, mask & 0xffffffff)||
					!write_register(chip, 0xa, (uint32_t)((mask >> 32 )&0xffffffff)))
				{
					applog(LOG_WARNING, "chip %s set coresfailed, ignored", chip->name);
					continue;
				}
				cgsleep_ms(delay);
			}
		}
		cgsleep_ms(200);
/*		for (j=0;j<chain->chip_count;j++)
		{
			clover_chip_t *chip = &chips[j];
			show_bist(chip);
			if (!write_register(chip, 0, 0x8|0x1))
			{
				applog(LOG_WARNING, "chip %s soft reset failed, ignored", chip->name);
				continue;
			}
		}*/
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
				dumpwork(work, result.nonce);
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
				applog(LOG_WARNING, "Submitted result from chip %s [%02x-%02x-%08x-%08x] of diff %d, %s", chip->name, result.midstate0, result.midstate1, result.nonce, result.ntime, (int)share_diff(work), work->job_id);
				nonces++;
			}
			free_work(sw);
		}
	}

	cgsleep_ms(10);

	return ((int64_t)nonces << 32) * chip->device_diff;
}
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

		if (!send_work(chip, work))
		{
			applog(LOG_ERR, "write work to chip %s failed", chip->name);
		}
		chip->rxfifo++;
	}
	//always return true to prevent getting stuck of the flow
	return true;
}

static void clover10_flush_work(struct cgpu_info *cgpu)
{
	clover_chip_t *chip = cgpu->device_data;

	chip->flush = true;	//标记清空队列就可以了
//	chip->rxfifo = 0;	//直接清空队列计数，触发send work
//	g_clover_ctx->context_flush = true;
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
	//.update_work = clover10_update_work,
	// .thread_shutdown = hfr_shutdown,
	// .thread_init = clover10_thread_init,
	// .identify_device = hfr_identify,
	.get_statline_before = clover10_get_statline_before,
	.min_diff = 1,
};
