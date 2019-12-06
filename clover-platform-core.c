#include <errno.h>
#include <math.h>

#include "clover-platform.h"

int opt_clover_voltage_levels = 0;
int opt_clover_level_chips = 0;
int opt_clover_level_voltage_mv = 0;
int opt_clover_device_freq = 0;
int opt_clover_power_limit_w = 3150;
int opt_clover_staging_freq = 100;

int opt_clover_level_voltage_start_mv = 410;
char *opt_clover_setup = NULL;

bool clover_setup_chains(clover_chain_t chains[])
{
	int i = 0;
	for (clover_chain_t *chain = chains; chain->name; chain++, i++)
	{
		if (chain->led)
			clover_led_set(chain->led, "trigger", "none");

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

		if (chain->gpio_cfg && (!gpio_init_output(chain->gpio_cfg, false, false)))
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_cfg, chain->name, strerror(errno));
			continue;
		}

		if (chain->gpio_plug && (!gpio_init_input(chain->gpio_plug, true) || !gpio_init_bias(chain->gpio_plug, "pull-up")))
		{
			applog(LOG_ERR, "GPIO %d of chain %s init failed:%s", chain->gpio_plug, chain->name, strerror(errno));
			continue;
		}

		bool value;
		if (chain->gpio_plug && (!gpio_get(chain->gpio_plug, &value) || !value))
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

		if (chain->eeprom_addr)
		{
			char filename[256];
			sprintf(filename, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);
			bool has_eeprom = clover_eeprom_read(filename, &chain->eeprom);
			if (!has_eeprom)
			{
				const char *default_serial = "CXXHSA1110000000";
				memset(&chain->eeprom, 0, sizeof(chain->eeprom));
				memcpy(&chain->eeprom.header.serial, default_serial, sizeof(clover_serial_t));
				applog(LOG_WARNING, "using default serial:%s", default_serial);
				applog(LOG_WARNING, "eeprom size %ld", sizeof(chain->eeprom));
			}
			else
			{
				applog(LOG_WARNING, "eeprom read successfully for chain %s, serial %16.16s", chain->name, (char *)&chain->eeprom.header.serial);

				if (chain->eeprom.body.temp_offsets[0] == 0xff)
				{
					applog(LOG_WARNING, "Temperature sensor data not found, mark calibrate");
					opt_clover_update_eeprom = true;
				}


			}
			if (opt_clover_update_eeprom||!has_eeprom)
			{
				applog(LOG_WARNING, "updating eeprom of chain %s", chain->name);
				opt_clover_update_eeprom = true;
			}

//			if (has_eeprom)
//			{
//				crlog(LOG_WARNING, "chain %s init with serial %@.@s", chain->name, sizeof(clover_serial_t), szieof(clover_serial_t), &chain->eeprom.header.serial);
//				//parse serial for board type
//				clover_board_type_t *bt = NULL;
//				for (clover_board_type_t *board_type = board_types; board_type->model_code; board_type++)
//				{
//					if (board_type->model_code == chain->eeprom.header.board[0])
//					{
//						bt = board_type ;
//						break;
//					}
//				}
//				if (bt)
//				{
//					crlog(LOG_WARNING, "use board type %c with %d x %d chips", bt->model_code, bt->level_chips, bt->voltage_levels);
//					chain->voltage_levels = bt->voltage_levels;
//					chain->level_chips = bt->level_chips;
//				}
//				else
//				{
//					crlog(LOG_WARNING, "UNKNOWN board type %c", bt->model_code);
//				}
//			}
		}

		chain->voltage_levels = opt_clover_voltage_levels;
		chain->level_chips = opt_clover_level_chips;
		chain->level_voltage_mv = opt_clover_level_voltage_mv;
		chain->startup_voltage_mv = opt_clover_level_voltage_start_mv;

		if (!chain->voltage_levels)
		{
			applog(LOG_ERR, "voltage level not set, chain %s setup failed", chain->name);
			return false;
		}
		if (!chain->level_chips)
		{
			applog(LOG_ERR, "level chips not set, chain %s setup failed", chain->name);
			return false;
		}
		if (!chain->startup_voltage_mv)
		{
			applog(LOG_ERR, "startup voltage not set, chain %s setup failed", chain->name);
			return false;
		}

		chain->chip_count = chain->voltage_levels * chain->level_chips;

		clover_chip_t *chips = calloc(chain->chip_count, sizeof(clover_chip_t));
		chain->chips = chips;
		for (int j=chain->chip_count-1; j>=0; j--)
		{
			clover_chip_t *chip = &chips[j];
			chip->id = j + 1;
			chip->device_diff = opt_clover_device_diff;
			chip->device_freq = opt_clover_device_freq;
			chip->flush = true;
			chip->temp_offset = CLOVER10_DEFAULT_TEMP_OFFSET;
			chip->disabled_core_count = CLOVER_CORES_PER_CHIP;
			chip->yield_long_term = -1;
			chip->yield_short_term = -1;
			pthread_mutex_init(&chip->yield_mutex, NULL);
			memset(chip->core_status, ' ', CLOVER_CORES_PER_CHIP * CLOVER_MULTI_CORE_FACTOR);
			sprintf(chip->name, "C-%s.%d", chain->name, chip->id);
		}

		chain->enabled = true;
	}
	return true;
}

bool clover_wait_for_cooling(clover_chain_t chains[], float target_temp)
{
	float max_board_temp;
	int c = 0;//reduce log
	do
	{
		max_board_temp = -40;
		for (clover_chain_t *chain = chains; chain->name; chain++)
		{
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
	return true;
}

bool clover_bringup_chain(clover_chain_t *chain, int adjust_threshold_mv, bool bypass_pll24m)
{
	if (!gpio_set(chain->gpio_reset, true))
	{
		applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
		return false;
	}
	cgsleep_ms(100);
	if (!gpio_set(chain->gpio_reset, false))
	{
		applog(LOG_WARNING, "chain %s set reset failed, ignored", chain->name);
		return false;
	}
	cgsleep_ms(100);

	bool chain_failed = false;
	for (int row=0;row<chain->voltage_levels && !chain_failed;row++)
	{
		for (int col=0;col<chain->level_chips && !chain_failed;col++)
		{
			clover_chip_t *chip = &chain->chips[row * chain->level_chips + col];
			applog(LOG_INFO, "setting up chip %s", chip->name);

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
				chip->temp_offset = (int)chain->eeprom.body.temp_offsets[row * chain->level_chips + col] + 200;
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
				chain->eeprom.body.temp_offsets[row * chain->level_chips + col] = chip->temp_offset - 200;
			}

			if (!clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
			{
				applog(LOG_WARNING, "chip %s get voltage failed, ignored", chip->name);
				return false;
			}

			float thv = adjust_threshold_mv / 1000.0;

			for (int i=0;(chip->voltage > thv) && (i<CLOVER_CORES_PER_CHIP);i++)
			{
				chip->core_mask <<= 1;
				chip->core_mask |= 1;

				clover_set_coremask(chain->spi_fd, chip->id, chip->core_mask);

				chip->disabled_core_count--;

				applog(LOG_WARNING, "chip %s voltage %.4f over %.4f, open core to lower the voltage", chip->name, chip->voltage, thv);

				cgsleep_ms(10);

				if (clover_get_voltage(chain->spi_fd, chip->id, &chip->voltage, 2))
				{
					applog(LOG_WARNING, "chip %s new voltage %.4f", chip->name, chip->voltage);
				}
			}

			chip->enabled = true;
			applog(LOG_WARNING, "setup finished:%s.%d", chain->name, chip->id);
			cgsleep_ms(10);
		}
	}
	applog(LOG_WARNING, "setup of chain %s with %d chips finished", chain->name, chain->chip_count);

	return true;
}

void clover_flush_work(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	uint8_t chip_id;
	applog(LOG_WARNING, "Chain %s flushing queue", chain->name);
	for (chip_id=0;chip_id<chain->chip_count;chip_id++)
	{
		clover_chip_t *chip = &chain->chips[chip_id];

		if (!chip->enabled)
			continue;

		chip->flush = true;	//标记清空队列
	}
}

bool clover_queue_full(struct cgpu_info *cgpu)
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


