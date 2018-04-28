/*
 * cgminer SPI driver for Dragonmint T1 devices
 *
 * Copyright 2013, 2014 Zefir Kurtisi <zefir.kurtisi@gmail.com>
 * Copyright 2018 Con Kolivas <kernel@kolivas.org>
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation; either version 3 of the License, or (at your option)
 * any later version.  See COPYING for more details.
 */

#include <stdlib.h>
#include <assert.h>
#include <fcntl.h>
#include <limits.h>
#include <unistd.h>
#include <stdbool.h>
#include <pthread.h>
#include <math.h>

#include "logging.h"
#include "miner.h"
#include "util.h"

#include "dragonmint_t1.h"
#include "dm_temp_ctrl.h"
#include "dm_fan_ctrl.h"

#include "sys/time.h"

#define T1_FANSPEED_INIT	(100)
#define T1_TEMP_TARGET_INIT	(60)
#define T1_TEMP_TARGET_RUN	(75)

struct T1_chain *chain[MAX_CHAIN_NUM];

uint8_t T1Pll[MCOMPAT_CONFIG_MAX_CHAIN_NUM] = {0};

/* FAN CTRL */
//dragonmint_fan_temp_s g_fan_ctrl;
static uint32_t show_log[MAX_CHAIN_NUM];
static uint32_t update_cnt[MAX_CHAIN_NUM];
static uint32_t write_flag[MAX_CHAIN_NUM];
static uint32_t check_disable_flag[MAX_CHAIN_NUM];

static int total_chains;
static int chains_tuned;

static dragonmint_reg_ctrl_t s_reg_ctrl;

hardware_version_e g_hwver;
//dragonmint_type_e g_type;
int g_reset_delay = 0xffff;
char volShowLog[MAX_CHAIN_NUM][256] = {0};
/* one global board_selector and spi context is enough */
//static struct board_selector *board_selector;

static int spi_status_err_cnt = 0;

/*
 * for now, we have one global config, defaulting values:
 * - ref_clk 16MHz / sys_clk 800MHz
 * - 2000 kHz SPI clock
 */
struct T1_config_options T1_config_options = {
	.ref_clk_khz = 16000, .sys_clk_khz = 800000, .spi_clk_khz = 2000,
};

/* override values with --bitmine-t1-options ref:sys:spi: - use 0 for default */
static struct T1_config_options *parsed_config_options;

int chain_plug[MAX_CHAIN_NUM] = {0};
int chain_flag[MAX_CHAIN_NUM] = {0};
int encore_flag[MAX_CHAIN_NUM] = {0};

extern int chain_encore_flag[MAX_CHAIN_NUM];

extern bool miner_retry_flag;

static double vidscale = 1;
static double pllscale = 1;

#define  LOG_VOL_PREFIX "/tmp/log/volAnalys"
void dragonmint_log_record(int cid, void* log, int len)
{
	FILE* fd;
	char fileName[128] = {0};

	sprintf(fileName, "%s%d.log", LOG_VOL_PREFIX, cid);
	fd = fopen(fileName, "w+");
	if (fd == NULL){
		//applog(LOG_ERR, "Open log File%d Failed!%d", cid, errno);
		applog(LOG_ERR, "Open log File%d Failed!%s", cid, strerror(errno));
		return;
	}

	fwrite(log, len, 1, fd);
	fflush(fd);
	fclose(fd);
}

/********** work queue */
static void wq_enqueue(struct thr_info *thr, struct T1_chain *t1)
{
	struct work *work = get_work(thr, thr->id);
	struct work_queue *wq;
	struct work_ent *we;
	int rolls = 0;

	wq = &t1->active_wq;

	while (42) {
		we = cgmalloc(sizeof(*we));

		we->work = work;
		INIT_LIST_HEAD(&we->head);

		mutex_lock(&t1->lock);
		list_add_tail(&we->head, &wq->head);
		wq->num_elems++;
		mutex_unlock(&t1->lock);

		if (wq->num_elems >= t1->num_active_chips * 2) {
			break;
		}
		if (rolls > work->drv_rolllimit) {
			work = get_work(thr, thr->id);
			continue;
		}
		work = make_clone(work);
		roll_work(work);
	}
}

static struct work *wq_dequeue(struct T1_chain *t1, bool sig)
{
	struct work_ent *we;
	struct work *work = NULL;
	struct work_queue *wq = &t1->active_wq;

	if (wq == NULL)
		return NULL;

	/* Sleep only a small duration if there is no work queued in case it's
	 * still refilling rather than we have no upstream work. */
	if (unlikely(!wq->num_elems && sig))
		cgsleep_ms(10);

	mutex_lock(&t1->lock);
	if (likely(wq->num_elems > 0)) {
		we = list_entry(wq->head.next, struct work_ent, head);
		work = we->work;

		list_del(&we->head);
		free(we);
		wq->num_elems--;
	}
	if (sig)
		pthread_cond_signal(&t1->cond);
	mutex_unlock(&t1->lock);

	return work;
}

/********** driver interface */
void exit_T1_chain(struct T1_chain *t1)
{
	if (t1 == NULL)
		return;
	free(t1->chips);
	mcompat_set_led(t1->chain_id, LED_OFF);
	mcompat_set_power_en(t1->chain_id, 0);
	t1->chips = NULL;

	free(t1);
}

static void config_vid(struct T1_chain *t1)
{
	int chain_id = t1->chain_id;

	if (opt_T1auto)
		opt_T1Vol[chain_id] = TUNE_VOLT_START;

	/* FIXME: support G9 */
	mcompat_set_vid(chain_id, STARTUP_VID);
	t1->iVid = STARTUP_VID;
	cgsleep_ms(500);
}

static bool prechain_detect(struct T1_chain *t1, int idxpll)
{
	const int pll_to_setvid = 88;	// 53=650M, 88=1000M
	int chain_id = t1->chain_id;

	assert(pll_to_setvid < idxpll);

	cgsleep_us(1000);

	t1->base_pll = idxpll;

	config_vid(t1);

	if (!t1_set_pll(t1, ADDR_BROADCAST, 0, pll_to_setvid))
		return false;
	/* Set voltage down at this point to avoid massive power draw as we
	 * increase frequency */
	if (!opt_T1auto && opt_T1VID[chain_id]) {
		mcompat_set_vid_by_step(chain_id, t1->iVid, opt_T1VID[chain_id]);
		t1->iVid = opt_T1VID[chain_id];
	} else
		t1->iVid = mcompat_find_chain_vid(chain_id, t1->num_active_chips, STARTUP_VID,
					  CHIP_VOLT_MAX);

	if (!t1_set_pll(t1, ADDR_BROADCAST, pll_to_setvid, idxpll))
		return false;
	/* Now fine tune voltage to the target level as voltage will have
	 * changed due to changing frequency */
	if (opt_T1auto || !opt_T1VID[chain_id])
		t1->iVid = mcompat_find_chain_vid(chain_id, t1->num_active_chips,
						  t1->iVid, opt_T1Vol[chain_id]);

	return true;
}

/*
 * BIST_START works only once after HW reset, on subsequent calls it
 * returns 0 as number of chips.
 */
static int chain_detect(struct T1_chain *t1)
{
	int cid = t1->chain_id;
	uint8_t n_chips = mcompat_cmd_bist_start(cid, ADDR_BROADCAST);
	if (unlikely(n_chips == 0 || n_chips > MAX_CHIP_NUM)){
		write_miner_ageing_status(AGEING_BIST_START_FAILED);
		return 0;
	}

	applog(LOG_WARNING, "%d: detected %d chips", cid, n_chips);

	cgsleep_ms(10);
/*
	if (!mcompat_cmd_bist_collect(cid, ADDR_BROADCAST))
	{
		applog(LOG_WARNING, "bist collect fail");
		return 0;
	}
*/

	applog(LOG_WARNING, "collect core success");

	return n_chips;
}

static struct T1_chain *pre_init_T1_chain(int chain_id)
{
	uint8_t buffer[4] = {0};
	struct T1_chain *t1 = cgcalloc(sizeof(*t1), 1);

	t1->chain_id = chain_id;

	applog(LOG_INFO, "pre %d: T1 init chain", t1->chain_id);

	//spi speed : 1.5625M
	mcompat_set_spi_speed(chain_id, SPI_SPEED_1562K);
	cgsleep_ms(10);

	if (!dm_cmd_resetall(chain_id, ADDR_BROADCAST, buffer)) {
		applog(LOG_ERR, "failed to reset chain %d!", chain_id);
		goto failure;
	}
	if (CMD_TYPE_T1 != (buffer[0] & 0xf0)) {
		applog(LOG_ERR, "incompatible chip type %02X for chain %d!", buffer[0] & 0xf0, chain_id);
		goto failure;
	}

	t1->num_chips = chain_detect(t1);
	cgsleep_ms(10);

	if ((t1->num_chips <= 0) || (t1->num_chips > MAX_CHIP_NUM)){
		spi_status_err_cnt++;

		if (chain_id == (MAX_CHAIN_NUM - 1)){
			if (spi_status_err_cnt >= MAX_CHAIN_NUM){
				write_miner_ageing_status(AGEING_ALL_SPI_STATUS_ERROR);
			}
			if ((spi_status_err_cnt >= 1) && (spi_status_err_cnt < MAX_CHAIN_NUM)){
				write_miner_ageing_status(AGEING_SPI_STATUS_ERROR);
			}
		}
		goto failure;
	}

	if (chain_id == (MAX_CHAIN_NUM - 1)){
		if (spi_status_err_cnt >= MAX_CHAIN_NUM){
			write_miner_ageing_status(AGEING_ALL_SPI_STATUS_ERROR);
		}
		if ((spi_status_err_cnt >= 1) && (spi_status_err_cnt < MAX_CHAIN_NUM)){
			write_miner_ageing_status(AGEING_SPI_STATUS_ERROR);
		}
	}

	/* override max number of active chips if requested */
	t1->num_active_chips = t1->num_chips;
	if (T1_config_options.override_chip_num > 0 &&
		t1->num_chips > T1_config_options.override_chip_num) {
		t1->num_active_chips = T1_config_options.override_chip_num;
		applog(LOG_WARNING, "%d: limiting chain to %d chips",
		 t1->chain_id, t1->num_active_chips);
	}

	t1->chips = cgcalloc(t1->num_active_chips, sizeof(struct T1_chip));
	return t1;

failure:
	exit_T1_chain(t1);
	return NULL;
}

static void get_voltages(struct T1_chain *t1)
{
	int i;

	//configure for vsensor
	mcompat_configure_tvsensor(t1->chain_id, ADDR_BROADCAST, 0);
	for (i = 0; i < t1->num_active_chips; i++)
		dragonmint_check_voltage(t1, i+1, &s_reg_ctrl);

	//configure for tsensor
	mcompat_configure_tvsensor(t1->chain_id, ADDR_BROADCAST, 1);

	dragonmint_get_voltage_stats(t1, &s_reg_ctrl);
}

/* Check the chip is +/-5mV from the average for the chain */
static bool balance_voltages(struct T1_chain *t1, bool all)
{
	int i, avg_vol, cid = t1->chain_id;
	struct T1_chip *chip;
	bool balanced;

	get_voltages(t1);
	avg_vol = s_reg_ctrl.average_vol[cid];

	/* Skip */
	goto out;

	/* Adjust high voltages down if possible */
	do {
		balanced = true;
		for (i = 1; i < t1->num_active_chips; i++) {

			chip = &t1->chips[i - 1];
			if (chip->nVol > avg_vol + 5) {
				/* Voltage is high, increase frequency if we can to
				 * increase current draw and decrease voltage. */
				if (chip->pll < T1_PLL_TUNE_MAX) {
					balanced = false;
					++chip->pll;
					applog(LOG_NOTICE, "T1 %d chip %d increasing PLL to %d for high voltage %d",
					       cid, i, chip->pll, chip->nVol);
					T1_SetT1PLLClock(t1, chip->pll, i);
					get_voltages(t1);
					avg_vol = s_reg_ctrl.average_vol[cid];
					if (!all)
						return false;
					continue;
				}
			}
		}
	} while (!balanced);
#if 0
	/* Alas turning frequency down does not appear to increase voltage so
	 * comment it out. */
	do {
		balanced = true;
		for (i = 1; i < t1->num_active_chips; i++) {
			int max;

			chip = &t1->chips[i - 1];
			chip1 = &t1->chips[i];
			chip2 = &t1->chips[i + 1];
			max = MAX(chip->nVol, chip1->nVol);
			max = MAX(max, chip2->nVol);
			if (max < avg_vol - 5) {
				/* Vice versa */
				if (chip->pll > T1_PLL_TUNE_MIN) {
					balanced = false;
					chip2->pll = chip1->pll = --chip->pll;
					applog(LOG_NOTICE, "T1 %d chip %d decreasing PLL to %d for low voltage %d",
					       cid, i, chip->pll, max);
					T1_SetT1PLLClock(t1, chip->pll, i);
					T1_SetT1PLLClock(t1, chip1->pll, i + 1);
					T1_SetT1PLLClock(t1, chip2->pll, i + 2);
					get_voltages(t1);
					avg_vol = s_reg_ctrl.average_vol[cid];
					if (!all)
						return false;
					continue;
				}
			}
		}
	} while (!balanced);
#endif
out:
	t1->voltagebalanced = true;
	applog(LOG_WARNING, "Chain %d Post Balance Voltage. Highest Vol:%8f, Average Vol:%8f, Lowest Vol:%8f.",
	       cid, s_reg_ctrl.highest_vol[cid], s_reg_ctrl.average_vol[cid], s_reg_ctrl.lowest_vol[cid]);
	return true;
}

static bool init_T1_chain(struct T1_chain *t1)
{
	int i;
	uint8_t src_reg[REG_LENGTH] = {0};
	uint8_t reg[REG_LENGTH] = {0};
	int chain_id = t1->chain_id;
	int num_chips;

	applog(LOG_INFO, "%d: T1 init chain", chain_id);

	mcompat_set_spi_speed(chain_id, SPI_SPEED_6250K);
	cgsleep_ms(1);

#ifdef USE_BISTMASK
	dm_cmd_resetbist(chain_id, ADDR_BROADCAST, reg);
	//cgsleep_ms(120);
	sleep(1);

	//bist mask
	mcompat_cmd_read_register(chain_id, 0x01, reg, REG_LENGTH);
	memcpy(src_reg, reg, REG_LENGTH);
	src_reg[7] = src_reg[7] | 0x10;
	mcompat_cmd_write_register(chain_id, ADDR_BROADCAST, src_reg, REG_LENGTH);
	cgsleep_us(200);
#endif

	applog(LOG_DEBUG, "%d: T1 init chain", chain_id);

	num_chips = chain_detect(t1);
	cgsleep_ms(10);

	if (num_chips != 0 && num_chips != t1->num_chips) {
		applog(LOG_WARNING, "T1 %d: Num chips failure", chain_id);
		goto failure;
	}

	/* Copy chain pll settings to every chip */
	for (i = 0; i < t1->num_chips; i++) {
		struct T1_chip *chip = &t1->chips[i];

		chip->pll = t1->pll;
	}

	if (!mcompat_cmd_bist_fix(chain_id, ADDR_BROADCAST)) {
		write_miner_ageing_status(AGEING_BIST_FIX_FAILED);
		goto failure;
	}

	cgsleep_us(200);
	//configure for vsensor
	mcompat_configure_tvsensor(chain_id, ADDR_BROADCAST, 0);

	for (i = 0; i < t1->num_active_chips; i++)
	{
		dragonmint_check_voltage(t1, i+1, &s_reg_ctrl);
	}

	//configure for tsensor
	mcompat_configure_tvsensor(chain_id, ADDR_BROADCAST, 1);

	dragonmint_get_voltage_stats(t1, &s_reg_ctrl);
	sprintf(volShowLog[chain_id], "+   %2d  |  %8f  |  %8f  |  %8f  |",chain_id,   \
	s_reg_ctrl.highest_vol[chain_id],s_reg_ctrl.average_vol[chain_id],s_reg_ctrl.lowest_vol[chain_id]);
	dragonmint_log_record(chain_id, volShowLog[chain_id], strlen(volShowLog[0]));
	applog(LOG_WARNING, 
		"Chain %d Voltage information. Highest Vol:%.0f, Average Vol:%.0f, Lowest Vol:%.0f",
		chain_id, s_reg_ctrl.highest_vol[chain_id], s_reg_ctrl.average_vol[chain_id],
		s_reg_ctrl.lowest_vol[chain_id]);

	for (i = 0; i < t1->num_active_chips; i++) {
        check_chip(t1, i);
	}

	applog(LOG_WARNING, "%d: found %d chips with total %d active cores",
	       chain_id, t1->num_active_chips, t1->num_cores);

	INIT_LIST_HEAD(&t1->active_wq.head);

	if (!opt_T1auto)
		balance_voltages(t1, true); // Ignore return value

	return t1;

failure:
	exit_T1_chain(t1);
	return NULL;
}

static bool dragonmint_preinit(int chain_id)
{
	mcompat_cfg_tsadc_divider(chain_id, 120);

	return prechain_detect(chain[chain_id], T1Pll[chain_id]);
}

/* Asynchronous work generation since get_work is a blocking function */
static void *T1_work_thread(void *arg)
{
	struct cgpu_info *cgpu = arg;
	struct T1_chain *t1 = cgpu->device_data;
	char tname[16];

	sprintf(tname, "T1_%dwork", t1->chain_id);
	RenameThread(tname);

	mutex_lock(&t1->lock);

	while (!pthread_cond_wait(&t1->cond, &t1->lock)) {
		mutex_unlock(&t1->lock);

		/* Only start filling the queue once we're 1/3 empty */
		if (t1->active_wq.num_elems < t1->num_active_chips * 4 / 3)
			wq_enqueue(cgpu->thr[0], t1);

		mutex_lock(&t1->lock);
	}

	return NULL;
}

static bool detect_T1_chain(void)
{
	int i, retries, chain_num = 0, chip_num = 0, iPll;

	applog(LOG_NOTICE, "T1: checking T1 chain");

	for(i = 0; i < MAX_CHAIN_NUM; i++) {
		if (chain_plug[i] != 1)
			continue;
		chain_num++;
		show_log[i] = 0;
		update_cnt[i] = 0;
		write_flag[i] = 0;
		check_disable_flag[i] = 0;
	}


	/* Go back and try chains that have failed after cycling through all of
	 * them. */
	for (retries = 0; retries < 3; retries++) {
		for (i = 0; i < MAX_CHAIN_NUM; i++) {
			if (chain_plug[i] != 1)
				continue;
			if (chain[i])
				continue;
			/* Power down first */
			applog(LOG_NOTICE, "chain%d: power down", i);
			mcompat_chain_power_down(i);
			sleep(3);
			/* Try different power-on modes */
			if (chain_encore_flag[i] == 0) {
				applog(LOG_NOTICE, "chain%d: encore first mode", i);
				mcompat_set_reset(i, 1);
				sleep(1);
				mcompat_set_power_en(i, 1);
				sleep(1);
				mcompat_set_reset(i, 0);
				sleep(1);
				mcompat_set_start_en(i, 1);
				sleep(1);
				mcompat_set_reset(i, 1);
				sleep(1);
			} else if (chain_encore_flag[i] == 1) {
				applog(LOG_NOTICE, "chain%d: encore second mode", i);
				mcompat_set_start_en(i, 1);
				mcompat_set_reset(i, 1);
				sleep(1);
				mcompat_set_power_en(i, 1);
				sleep(1);
				mcompat_set_start_en(i, 0);
				mcompat_set_reset(i, 0);
				sleep(1);
				mcompat_set_start_en(i, 1);
				mcompat_set_reset(i, 1);
				sleep(1);
			} else if (chain_encore_flag[i] == 2) {
				applog(LOG_NOTICE, "chain%d: encore third mode", i);
				mcompat_set_power_en(i, 1);
				sleep(1);
				mcompat_set_start_en(i, 1);
				sleep(1);
				mcompat_set_reset(i, 1);
				sleep(1);
				mcompat_set_reset(i, 0);
				sleep(1);
				mcompat_set_reset(i, 1);
				sleep(1);
			} else {
				applog(LOG_NOTICE, "chain%d: encore fourth mode", i);
				mcompat_set_power_en(i, 1);
				sleep(1);
				mcompat_set_reset(i, 1);
				sleep(1);
				mcompat_set_start_en(i, 1);
				sleep(1);
			}
			/* pre-init chain */
			if ((chain[i] = pre_init_T1_chain(i))) {
				total_chains++;
				chain_flag[i] = 1;
				if (chain[i]->num_chips > chip_num)
					chip_num = chain[i]->num_chips;
			}
		}
	}

	// reinit platform with real chain number and chip number
	applog(LOG_NOTICE, "platform re-init: chain_num(%d), chip_num(%d)", chain_num, chip_num);
	sys_platform_exit();
	sys_platform_init(PLATFORM_ZYNQ_HUB_G19, MCOMPAT_LIB_MINER_TYPE_T1, chain_num, chip_num);

	for (i = 0; i < MAX_CHAIN_NUM; i++) {
		if (chain_plug[i] != 1)
			continue;
		if (chain[i] == NULL){
			applog(LOG_ERR, "init %d T1 chain fail", i);
			encore_flag[i] = 1;
		}

		// re-config spi speed after platform init
		mcompat_set_spi_speed(i, SPI_SPEED_1562K);
		cgsleep_ms(10);
	}

	sleep(5);

	// init temp ctrl
	c_temp_cfg tmp_cfg;
	dm_tempctrl_get_defcfg(&tmp_cfg);
	/* Set initial target temperature lower for more reliable startup */
	tmp_cfg.tmp_target = T1_TEMP_TARGET_INIT;	// target temperature
	tmp_cfg.tmp_thr_hi = 95;		// high temperature threshold
	tmp_cfg.tmp_thr_pd = 105;		// chain power down temperature
	tmp_cfg.tmp_exp_time = 2000;	// update temperature once 2 seconds
	dm_tempctrl_init(&tmp_cfg);
//	dm_tempctrl_init(NULL); 		// using default cfg

	// start fan ctrl thread
	c_fan_cfg fan_cfg;
	dm_fanctrl_get_defcfg(&fan_cfg);
	fan_cfg.preheat = false;		// disable preheat
	fan_cfg.fan_speed = T1_FANSPEED_INIT;
	dm_fanctrl_init(&fan_cfg);
//	dm_fanctrl_init(NULL);			// using default cfg
	pthread_t tid;
	pthread_create(&tid, NULL, dm_fanctrl_thread, NULL);

	for(i = 0; i < MAX_CHAIN_NUM; i++) {
		if (chain_flag[i] != 1)
			continue;
		if (!dragonmint_preinit(i)) {
			chain_flag[i] = 0;
			encore_flag[i] = 1;
			exit_T1_chain(chain[i]);
		}
	}

	for(i = 0; i < MAX_CHAIN_NUM; i++) {
		if (chain_flag[i] != 1){
			continue;
		}
		if (!init_T1_chain(chain[i]))
		{
			applog(LOG_ERR, "init %d T1 chain fail", i);
			chain_flag[i] = 0;
			encore_flag[i] = 1;
			continue;
		}
	}

	for(i = 0; i < MAX_CHAIN_NUM; i++) {
		struct cgpu_info *cgpu;
		struct T1_chain *t1;
		pthread_t pth;

		if (chain_flag[i] != 1)
			continue;

		cgpu = cgcalloc(sizeof(*cgpu), 1);
		cgpu->drv = &dragonmintT1_drv;
		cgpu->name = "DragonmintT1.SingleChain";
		cgpu->threads = 1;
		cgpu->chainNum = i;

		cgpu->device_data = t1 = chain[i];

		iPll = T1Pll[i];

		if ((chain[i]->num_chips <= MAX_CHIP_NUM) && (chain[i]->num_cores <= MAX_CORES)) {
			cgpu->mhs_av = (double)PLL_Clk_12Mhz[iPll].speedMHz * 2ull * (chain[i]->num_cores);
		} else {
			cgpu->mhs_av = 0;
			chain_flag[i] = 0;
			encore_flag[i] = 1;
		}

		chain[i]->cgpu = cgpu;
		add_cgpu(cgpu);

		mcompat_set_led(i, LED_ON);
		applog(LOG_WARNING, "Detected the %d T1 chain with %d chips / %d cores",
			i, chain[i]->num_active_chips, chain[i]->num_cores);

		mutex_init(&t1->lock);
		pthread_cond_init(&t1->cond, NULL);
		pthread_create(&pth, NULL, T1_work_thread, cgpu);
	}

	if (!total_chains)
		return false;

	/* Now adjust target temperature for runtime setting */
	tmp_cfg.tmp_target = T1_TEMP_TARGET_RUN;
	dm_tempctrl_set(&tmp_cfg);

	return true;
}

/* Probe SPI channel and register chip chain */
void T1_detect(bool hotplug)
{
	struct timeval test_tv;
	int i;

	if (hotplug)
		return;

	/* parse bimine-t1-options */
	if (opt_dragonmint_t1_options != NULL && parsed_config_options == NULL) {
		int ref_clk = 0;
		int sys_clk = 0;
		int spi_clk = 0;
		int override_chip_num = 0;
		int wiper = 0;

		sscanf(opt_dragonmint_t1_options, "%d:%d:%d:%d:%d",
		 &ref_clk, &sys_clk, &spi_clk,  &override_chip_num,
	 &wiper);
		if (ref_clk != 0)
			T1_config_options.ref_clk_khz = ref_clk;
		if (sys_clk != 0) {
			if (sys_clk < 100000)
				quit(1, "system clock must be above 100MHz");
			T1_config_options.sys_clk_khz = sys_clk;
		}
		if (spi_clk != 0)
			T1_config_options.spi_clk_khz = spi_clk;
		if (override_chip_num != 0)
			T1_config_options.override_chip_num = override_chip_num;
		if (wiper != 0)
			T1_config_options.wiper = wiper;

		/* config options are global, scan them once */
		parsed_config_options = &T1_config_options;
	}

	applog(LOG_DEBUG, "T1 detect");
	memset(&s_reg_ctrl,0,sizeof(s_reg_ctrl));

	g_hwver = dragonmint_get_hwver();
//	g_type = dragonmint_get_miner_type();

	// FIXME: get correct hwver and chain num to init platform
	sys_platform_init(PLATFORM_ZYNQ_HUB_G19, MCOMPAT_LIB_MINER_TYPE_T1, MAX_CHAIN_NUM, MAX_CHIP_NUM);

    applog(LOG_NOTICE, "vid type detected: %d", misc_get_vid_type());

	// set fan speed high to get to a lower startup temperature
	dm_fanctrl_set_fan_speed(T1_FANSPEED_INIT);

	//dragonmint_miner_init_voltage_flag();
	for (i = 0; i < MAX_CHAIN_NUM; i++)
		dragonmint_miner_get_encore_flag(i);

	for (i = MAX_CHAIN_NUM - 1; i >= 0; i--)
	{
		if (mcompat_get_plug(i) == 0)
		{
			chain_plug[i] = 1;
			applog(LOG_INFO, "chain:%d the plat is inserted", i);
		}
		else
		{
			applog(LOG_INFO, "chain:%d the plat is not inserted", i);
			write_miner_ageing_status(AGEING_PLUG_STATUS_ERROR);
		}
		// power down to avoid to run with working freq and highest voltage
		applog(LOG_NOTICE, "chain%d: power down", i);
		mcompat_chain_power_down(i);
	}

	sleep(3);	// wait for powerdown done

	/* If hardware version is g19, continue init cgminer. Else power off*/
	if (HARDWARE_VERSION_G19 == g_hwver) {
		applog(LOG_INFO, "The hardware version is G19");
		for(i = 0; i < MAX_CHAIN_NUM; i++) {
			if (chain_plug[i] != 1)
				continue;

			/* Sets initial voltage to very high to get chips
			 * initialised. */
			mcompat_set_vid(i, STARTUP_VID);
		}
	} else if (HARDWARE_VERSION_G9 == g_hwver) {
		applog(LOG_INFO, "The hardware version is G9");
		mcompat_set_vid(0, STARTUP_VID);
	} else {
		for(i = 0; i < MAX_CHAIN_NUM; i++)
		{
			applog(LOG_ERR, "Unknown hwver, chain%d power down", i);
			mcompat_chain_power_down(i);
		}
		write_miner_ageing_status(AGEING_HW_VERSION_ERROR);
		return;
	}

	// update time
	for (i = 0; i < 100; i++) {
		cgtime(&test_tv);
		if (test_tv.tv_sec > 1000000000)
			break;

		cgsleep_ms(500);
	}

	for(i = 0; i < MAX_CHAIN_NUM; ++i) {
		int pll;

		/* Tune voltage to highest frequency in Performance mode, and
		 * lowest frequency in efficient mode. */
		if (opt_T1auto) {
			if (opt_T1_performance)
				pll = MAX_PLL;
			else if (opt_T1_efficient)
				pll = MIN_PLL;
			else
				pll = DEFAULT_PLL;
		} else
			pll = opt_T1Pll[i];
		T1Pll[i] = T1_ConfigT1PLLClock(pll);
	}

	if (opt_T1_efficient) {
		/* Can sacrifice up to 1.4% hashrate for given power consumption
		 * rise. */
		vidscale = 1.014;
		/* Must have at least 0.9% rise to be worth the extra power consumption. */
		pllscale = 0.991;
	}

	if (detect_T1_chain())
	{
		dragonmint_miner_init_retry();

		applog(LOG_WARNING, "T1 detect finish");
		return;
	}
	else
	{
		dragonmint_miner_init_retry();
	}
}

#define VOLTAGE_UPDATE_INT  121
#define WRITE_CONFG_TIME  60
#define CHECK_DISABLE_TIME  59

char szShowLog[MAX_CHAIN_NUM][MAX_CHIP_NUM][256] = {0};
#define  LOG_FILE_PREFIX "/tmp/log/analys"

char cLevelError1[3] = "!";
char cLevelError2[3] = "#";
char cLevelError3[3] = "$";
char cLevelError4[3] = "%";
char cLevelError5[3] = "*";
char cLevelNormal[3] = "+";

void Dragonmint_Log_Save(struct T1_chip *chip,int nChip,int nChain)
{
	char szInNormal[8] = {};

	if (chip->hw_errors > 0){
		strcat(szInNormal,cLevelError1);
	}
	if (chip->stales > 0){
		strcat(szInNormal,cLevelError2);
	}
	if (chip->num_cores < 32){
		strcat(szInNormal,cLevelError4);
	}
	if ((chip->nVol > 440) || (chip->nVol < 360)){
		strcat(szInNormal,cLevelError5);
	}

	if ((chip->hw_errors == 0) && (chip->stales == 0) && ((chip->nVol < 440) && (chip->nVol > 360)) && (chip->num_cores == 32)){
		strcat(szInNormal,cLevelNormal);
	}

	sprintf(szShowLog[nChain][nChip], "\n%-8s|%32d|%8d|%8d|%8d|%8d|%8d|%8d|%8d",szInNormal,chip->nonces_found,
		chip->hw_errors, chip->stales,chip->temp,chip->nVol,chip->num_cores,nChip,nChain);
}

void dragonmint_log_print(int cid, void* log, int len)
{
	FILE* fd;
	char fileName[128] = {0};

	sprintf(fileName, "%s%d.log", LOG_FILE_PREFIX, cid);
	fd = fopen(fileName, "w+");
	if (fd == NULL){
		applog(LOG_ERR, "Open log File%d Failed!", cid);
		return;
	}

	fwrite(log, len, 1, fd);
	fflush(fd);
	fclose(fd);
}

#if 0
/* Throttle an entire chain if it's overheating */
static void T1_throttle(struct T1_chain *t1)
{
	int i;

	if (t1->pll <= T1_PLL_MIN)
		return;
	t1->pll--;
	T1_SetT1PLLClock(t1, t1->pll, 0);
	for (i = 0; i < t1->num_active_chips; i++)
		t1->chips[i].pll = t1->pll;
	t1->throttle = false;
	applog(LOG_WARNING, "Throttling T1 %d to PLL %d due to overheat", t1->chain_id,
	       t1->pll);
}

/* Raise a chain back to its baseline pll only once temperature is optimal */
static void T1_raise(struct T1_chain *t1)
{
	int i;

	/* We've already checked that t1->pll < t1->base_pll */
	t1->pll++;
	T1_SetT1PLLClock(t1, t1->pll, 0);
	for (i = 0; i < t1->num_active_chips; i++)
		t1->chips[i].pll = t1->pll;
	applog(LOG_NOTICE, "Returning T1 %d to PLL %d due to safe temperature",
	       t1->chain_id, t1->pll);
}

#define T1_THROTTLED(t1) ((t1)->pll < (t1)->base_pll)
#endif

/* Invalidate all statistics during buffer underruns and while hardware isn't
 * running at its optimal temperature. */
static void reset_tune(struct T1_chain *t1)
{
	struct timeval now;
	int i;

	cgtime(&now);
	copy_time(&t1->cycle_start, &now);
	t1->cycles = 0;

	for (i = 0; i < t1->num_active_chips; i++) {
		struct T1_chip *chip;

		chip = &t1->chips[i];
		copy_time(&chip->cycle_start, &now);
		chip->cycles = 0;
	}
}

static void T1_set_optimal_vid(struct T1_chain *t1, int cid)
{
	double best = 0, product[T1_VID_TUNE_RANGE] = {};
	int i, vid = t1->iVid;

	for (i = 0; i < T1_VID_TUNE_RANGE; i++)
		product[i] = t1->vidproduct[i] * pow(vidscale, i);

	for (i = 0; i < T1_VID_TUNE_RANGE; i++) {
		applog(LOG_ERR, "vid%d: product=%.5f, hwerr=%.5f", 
			i, t1->vidproduct[i], t1->vidhwerr[i]);
		if (!best || (product[i] >= best && t1->vidhwerr[i] < 0.2)) {
			best = product[i];
			vid = i;
		}
		/* Reset values for clean reuse */
		t1->vidproduct[i] = 0;
	}

	t1->optimalVid = vid;
	t1->VidOptimal = true;

	mcompat_set_vid_by_step(cid, t1->iVid, vid);
	t1->iVid = vid;

	get_voltages(t1);
	/* Store the optimal voltage for readjusting after PLL changes */
	t1->optimal_vol = s_reg_ctrl.average_vol[cid];

	/* Set opt_T1VID for saving to config file */
	opt_T1VID[cid] = t1->iVid;

	for (i = 0; i < T1_PLL_TUNE_RANGE; i++)
		t1->pllvid[i] = t1->iVid;
}

/* This returns the best absolute product */
static double T1_best_vid_product(struct T1_chain *t1)
{
	double best = 0;
	int i;

	for (i = 0; i < T1_VID_TUNE_RANGE; i++) {
		if (t1->vidproduct[i] > best)
			best = t1->vidproduct[i];
	}
	return best;
}

static void T1_set_optimal_pll(struct T1_chain *t1, int cid)
{
	double best = 0, product[T1_PLL_TUNE_RANGE] = {};
	int i, pll = t1->pll, best_offset = 0;

	for (i = 0; i < T1_PLL_TUNE_RANGE; i++)
		product[i] = t1->pllproduct[i] * pow(pllscale, i);

	for (i = 0; i < T1_PLL_TUNE_RANGE; i++) {
		applog(LOG_ERR, "pll%d: product=%.5f, hwerr=%.5f", 
			i + T1_PLL_TUNE_MIN, t1->pllproduct[i], t1->pllhwerr[i]);
		if (!best || (product[i] > best && t1->pllhwerr[i] < 0.2)) {
			best = product[i];
			pll = i + T1_PLL_TUNE_MIN;
			best_offset = i;
		}
		t1->pllproduct[i] = 0;
	}

	t1->optimalPll = pll;
	t1->pllOptimal = true;

	t1_set_pll(t1, ADDR_BROADCAST, t1->pll, pll);

	/* Set opt_T1Pll for saving to config file */
	opt_T1Pll[cid] = PLL_Clk_12Mhz[t1->pll].speedMHz;

	/* Readjust iVid if we changed it during tuning */
	if (t1->iVid != t1->pllvid[best_offset]) {
		mcompat_set_vid_by_step(cid, t1->iVid, t1->pllvid[best_offset]);
		t1->iVid = t1->pllvid[best_offset];
		opt_T1VID[cid] = t1->iVid;
	}
}

static double T1_best_pll_product(struct T1_chain *t1)
{
	double best = 0;
	int i;

	for (i = 0; i < T1_PLL_TUNE_RANGE; i++) {
		if (t1->pllproduct[i] > best)
			best = t1->pllproduct[i];
	}
	return best;
}

static void T1_save_config(void)
{
	FILE *fcfg;

	fcfg = fopen("/config/cgminer.conf", "w");
	if (unlikely(fcfg == NULL)) {
		applog(LOG_ERR, "Failed to open /config/cgminer.conf for writing!");
		return;
	}

	write_config(fcfg);
	fflush(fcfg);
	fclose(fcfg);
}

static void T1_tune_complete(struct T1_chain *t1, int cid, struct cgpu_info *cgpu)
{
	int i;

	applog(LOG_WARNING, "T1 %d tuning complete, optimal VID %d PLL %d", cid,
	       t1->iVid, t1->pll);
	/* Increase diff once tuning is over to decrease bus load */
	cgpu->drv->max_diff = 1024;
	t1->sampling = false;
	/* Reset hw error count to ignore noise during tuning. */
	for(i = 0; i < t1->num_active_chips; ++i)
		t1->chips[i].hw_errors = 0;
	if (++chains_tuned < total_chains)
		return;

	applog(LOG_WARNING, "Tuning complete, saving results to config file");
	/* Change t1auto to false to save to config to disable tuning
	 * on next run. */
	opt_T1auto = false;
	T1_save_config();
	/* Reset all stats after tuning */
	zero_stats();
}

static void T1_tune(struct T1_chain *t1, int cid, struct cgpu_info *cgpu)
{
	double product, tdiff, best, hw_rate;
	int offset, i, hwerr, hw_diff;
	struct timeval now;

	cgtime(&now);
#if 0
	/* TODO to be enabled when checked functioning properly. */
	if (t1->health_start)
		goto health_check;
#endif
	/* Voltage balancing is the last step so once this is done no more
	 * tuning is needed. */
	if (t1->voltagebalanced)
		return;

	if (t1->pllOptimal)
		goto balance_voltage;

	if (unlikely(!t1->cycle_start.tv_sec || cgpu->drv->max_diff > 129)) {
		cgpu->drv->max_diff = 129;
		copy_time(&t1->cycle_start, &now);
		t1->cycles = 0;
		return;
	}

	if (t1->cycles < T1_CYCLES_CHAIN)
		return;

	tdiff = ms_tdiff(&now, &t1->cycle_start);
	product = (double)t1->cycles / tdiff;

	// hwerr stat.
	hwerr = 0;
	for(i = 0; i < t1->num_active_chips; ++i)
		hwerr += t1->chips[i].hw_errors;
	hw_diff = hwerr - t1->hw_errors;
	t1->hw_errors = hwerr;
	hw_rate = (double) hw_diff / tdiff;

	applog(LOG_NOTICE, "Chain %d cycles %d, hw %d, vid %d, pll %d, %.1fms product %f, hwrate %f",
	       cid, t1->cycles, hw_diff, t1->iVid, t1->pll, tdiff, product, hw_rate);
	reset_tune(t1);

	if (!t1->sampling) {
		/* Discard the first lot of samples due to changing diff on
		 * startup and possible init times invalidating data. */
		t1->sampling = true;
		return;
	}

	if (t1->VidOptimal)
		goto tune_freq;

	best = T1_best_vid_product(t1);
	t1->vidproduct[t1->iVid] = product;
	t1->vidhwerr[t1->iVid] = hw_rate;
	/* Don't keep going lower voltage in Performance mode if there's been
	 * a large drop in product as any further may be unstable */
	if (t1->iVid < T1_VID_MAX && (!opt_T1_performance || product > best * 0.9)) {
		mcompat_set_vid(cid, ++t1->iVid);
		get_voltages(t1);
		if (s_reg_ctrl.average_vol[cid] > TUNE_VOLT_MIN) {
			applog(LOG_NOTICE, "Chain% d testing iVid %d avg voltage %.0f",
			       cid, t1->iVid, s_reg_ctrl.average_vol[cid]);
			return;
		}
	}

	/* Now find the iVid that corresponds with highest product */
	T1_set_optimal_vid(t1, cid);
	applog(LOG_WARNING, "T1 %d optimal iVid set to %d, beginning freq tune",
	       cid, t1->iVid);
	return;

tune_freq:
	best = T1_best_pll_product(t1);
	offset = t1->pll - T1_PLL_TUNE_MIN;
	t1->pllproduct[offset] = product;
	t1->pllhwerr[offset] = hw_rate;
	if (t1->pll < T1_PLL_TUNE_MAX && product > best) {
		/* Only keep increasing frequency if product has been
		 * increasing. */
		applog(LOG_NOTICE, "Chain %d testing pll %d", cid, ++t1->pll);
		T1_SetT1PLLClock(t1, t1->pll, 0);
		if (!opt_T1_efficient && t1->iVid > T1_VID_MIN) {
			get_voltages(t1);
			if (s_reg_ctrl.average_vol[cid] < t1->optimal_vol) {
				applog(LOG_WARNING, "Chain %d dropping VID to %d due to PLL %d lowering voltage to %.0f",
				       cid, --t1->iVid, t1->pll, s_reg_ctrl.average_vol[cid]);
				mcompat_set_vid(cid, t1->iVid);
			}
		}
		/* Store the iVid associated with this pll */
		t1->pllvid[offset] = t1->iVid;
		return;
	}

	T1_set_optimal_pll(t1, cid);
	applog(LOG_WARNING, "Chain %d optimal pll set to %d Mhz",
	       cid, PLL_Clk_12Mhz[t1->pll].speedMHz);

balance_voltage:
	if (balance_voltages(t1, false))
		T1_tune_complete(t1, cid, cgpu);
	return;
#if 0
health_check:
	/* Check vid and pll either side of current optimal to see if conditions
	 * have changed every hour. */
	if (now.tv_sec - t1->health_start < 3600)
		return;
	if (cgpu->drv->max_diff > 129) {
		/* Decrease diff again for sampling */
		cgpu->drv->max_diff = 129;
		reset_tune(t1);
		t1->VidOptimal = false;
		t1->pllOptimal = false;
		return;
	}
	if (t1->cycles < T1_CYCLES_CHAIN)
		return;

	tdiff = ms_tdiff(&now, &t1->cycle_start);
	product = (double)t1->cycles / tdiff;
	applog(LOG_NOTICE, "T1 %d cycles %d, iVid %d, pll %d, %.1fms product %f",
	       cid, t1->cycles, t1->iVid, t1->pll, tdiff, product);
	reset_tune(t1);
	if (!t1->sampling) {
		t1->sampling = true;
		if (t1->iVid > T1_VID_MIN && t1->iVid > t1->base_iVid) {
			t1->iVid--;
			mcompat_set_vid(cid, t1->iVid);
		}
		applog(LOG_NOTICE, "T1 %d health testing iVid %d", cid, t1->iVid);
		return;
	}
	if (t1->pllOptimal)
		goto balance_health;

	if (t1->VidOptimal)
		goto pll_health;

	t1->vidproduct[t1->iVid] = product;
	if (t1->iVid < t1->optimalVid + 1 && t1->iVid < T1_VID_MAX) {
		mcompat_set_vid(cid, ++t1->iVid);
		get_voltages(t1);
		if (s_reg_ctrl.lowest_vol[cid] > CHIP_VOLT_MIN) {
			applog(LOG_NOTICE, "T1 %d health testing iVid %d avg voltage %.0f",
			       cid, t1->iVid, s_reg_ctrl.average_vol[cid]);
			return;
		}
	}
	T1_set_optimal_vid(t1, cid);
	applog(LOG_WARNING, "T1 %d healthy iVid set to %d, beginning freq health check",
	       cid, t1->iVid);

	/* We allow testing of lower than the initial pll unlike Vid since it
	 * won't adversely affect voltage */
	if (t1->pll > T1_PLL_TUNE_MIN)
		t1->pll--;
	applog(LOG_NOTICE, "T1 %d health testing pll %d", cid, t1->pll);
	T1_SetT1PLLClock(t1, t1->pll, 0);
	return;

pll_health:
	offset = t1->pll - T1_PLL_TUNE_MIN;
	t1->pllproduct[offset] = product;
	if (t1->pll < t1->optimalPll + 1 && t1->pll < T1_PLL_TUNE_MAX) {
		applog(LOG_NOTICE, "T1 %d health testing pll %d", cid, ++t1->pll);
		T1_SetT1PLLClock(t1, t1->pll, 0);
		return;
	}
	T1_set_optimal_pll(t1, cid);
	applog(LOG_WARNING, "T1 %d healthy pll set to %d Mhz, beginning voltage balancing",
	       cid, PLL_Clk_12Mhz[t1->pll].speedMHz);

balance_health:
	if (balance_voltages(t1, false)) {
		cgpu->drv->max_diff = 1024;
		t1->sampling = false;
		t1->health_start = now.tv_sec;
	}
#endif
}

#define MAX_NONCE_SLEEP 100

static int64_t T1_scanwork(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	struct T1_chain *t1 = cgpu->device_data;
	int cid = t1->chain_id, i;
	struct T1_chip *chip;
	int64_t hashes = 0;
	uint32_t nonce;
	uint8_t chip_id;
	uint8_t job_id;
	uint16_t micro_job_id;
	uint8_t reg[REG_LENGTH] = {0};
	bool autononce = true;
	int timer_sleep = 10;
	int slept = 0;
	bool nononce = false;

	if ((t1->num_cores == 0) || (t1->num_cores > MAX_CORES)) {
		cgpu->deven = DEV_DISABLED;
		return 0;
	}

	/* Spurious wakeups are harmless */
	pthread_cond_signal(&t1->cond);

	/* Poll queued results. A full nonce range takes about 200ms to scan so
	 * we're unlikely to need more work until then. Poll every 10ms for up
	 * to 100ms using a reentrant function to avoid having any latency from
	 * processing received nonces and avoid sleeping too long. */
	while (true) {
		struct work *work;

		if (!get_nonce(t1, (uint8_t*)&nonce, &chip_id, &job_id, (uint8_t*)&micro_job_id)) {
			if (timer_sleep < MAX_NONCE_SLEEP && !thr->work_restart && !nononce) {
				/* Do not sleep more than twice if no results */
				nononce = true;
				slept += cgsleep_ms_r(&t1->cgt, timer_sleep);
				timer_sleep += 10;
				continue;
			}
			/* Disable any further sleeps */
			timer_sleep = MAX_NONCE_SLEEP;
			if (autononce) {
				/* Check once more after autononce is disabled
				 * in case we just missed the last one */
				mcompat_cmd_auto_nonce(cid, 0, REG_LENGTH);  // disable auto get nonce
				autononce = false;
				continue;
			} else
				break;
		}
		nononce = false;
		nonce = bswap_32(nonce);
		if (chip_id < 1 || chip_id > t1->num_active_chips)
		{
			applog(LOG_WARNING, "%d: wrong chip_id %d", cid, chip_id);
			continue;
		}
		if (job_id < 1 || job_id > 4)
		{
			applog(LOG_WARNING, "%d: chip %d: result has wrong ""job_id %d", cid, chip_id, job_id);
			continue;
		}
		chip = &t1->chips[chip_id - 1];
		work = chip->work[job_id - 1];
		if (work == NULL)
		{
			/* already been flushed => stale */
			applog(LOG_INFO, "%d: chip %d: stale nonce 0x%08x", cid, chip_id, nonce);
			chip->stales++;
			continue;
		}
		work->micro_job_id = micro_job_id;
		memcpy(work->data, &(work->pool->vmask_001[micro_job_id]), 4);

		if (!submit_nonce(thr, work, nonce))
		{
			applog(LOG_INFO, "%d: chip %d: invalid nonce 0x%08x", cid, chip_id, nonce);
			applog(LOG_INFO, "micro_job_id %d", micro_job_id);
			chip->hw_errors++;
			continue;
		}
		applog(LOG_INFO, "YEAH: %d: chip %d / job_id %d: nonce 0x%08x", cid, chip_id, job_id, nonce);
		chip->nonces_found++;
		hashes += work->device_diff;
		chip->cycles++;
		t1->cycles++;
	}

	cgsleep_prepare_r(&t1->cgt);

	if (thr->work_restart) {
		if (!dm_cmd_resetjob(cid, ADDR_BROADCAST, reg))
			 applog(LOG_WARNING, "T1 %d clear work failed", cid);

		/* Flush the work chips were currently hashing */
		for (i = 0; i < t1->num_active_chips; i++) {
			int j;

			struct T1_chip *chip = &t1->chips[i];
			for (j = 0; j < 2; j++) {
				if (!chip->work[j])
					continue;
				//applog(LOG_DEBUG, "%d: flushing chip %d, work %d: 0x%p",
				// cid, i, j + 1, work);
				free_work(chip->work[j]);
			}
			chip->last_queued_id = 0;
		}

		/* Flush any work in the driver queue */
		while (t1->active_wq.num_elems > 0) {
			/* We don't want to signal wq_dequeue to get more
			 * work until we've emptied the queue */
			struct work *work = wq_dequeue(t1, false);

			free_work(work);
		}
		pthread_cond_signal(&t1->cond);
		/* Reset tuning parameters since dropping work on block change
		 * can adversely affect hashrate */
		reset_tune(t1);
	}

	//applog(LOG_WARNING, "Chain %0d ok to setwork t1_scanwork\r",cid);

	if (thr->work_restart || mcompat_cmd_read_register(cid, MAX_CHIP_NUM >> 1, reg, REG_LENGTH)) {
		uint8_t qstate = reg[9] & 0x03;

		/* qstate will always be 0x0 when work_restart is set */
		if (qstate != 0x03) {
			if (qstate == 0x0) {
				//applog(LOG_NOTICE, "qstate == 0x0,the number of work is %d. \t", t1->active_wq.num_elems);
				for (i = t1->num_active_chips; i > 0; i--) {
					struct T1_chip *chip = &t1->chips[i - 1];
					struct work *work = wq_dequeue(t1, true);
					uint8_t c = i;

					if (unlikely(!work)) {
						reset_tune(t1);
						applog(LOG_WARNING, "T1 %d main work underrun", cid);
						cgsleep_ms(10);
						break;
					}
					if (set_work(t1, c, work, 0))
						chip->nonce_ranges_done++;
				}
			}

			//applog(LOG_NOTICE, "qstate is not 0x0,the number of work is %d. \t", t1->active_wq.num_elems);
			for (i = t1->num_active_chips; i > 0; i--) {
				struct T1_chip *chip = &t1->chips[i - 1];
				struct work *work = wq_dequeue(t1, true);
				uint8_t c = i;

				if (unlikely(!work)) {
					/* Demote this message since it's the
					 * backup queue and not critical */
					applog(LOG_INFO, "T1 %d backup work underrun", cid);
					break;
				}
				if (set_work(t1, c, work, 0))
					chip->nonce_ranges_done++;
			}
		}
	}

	// update temperature once 3 seconds
	if (unlikely(TEMP_DANGEROUS == dm_tempctrl_update_chain_temp(cid))) {
		cgpu->shutdown = true;
//		exit_T1_chain(t1);
	}
	cgpu->temp_min = (double)g_chain_tmp[cid].tmp_lo;
	cgpu->temp_max = (double)g_chain_tmp[cid].tmp_hi;
	cgpu->temp     = (double)g_chain_tmp[cid].tmp_avg;

	if (!thr->work_restart && opt_T1auto)
		T1_tune(t1, cid, cgpu);

	mcompat_cmd_auto_nonce(cid, 1, REG_LENGTH);  // enable auto get nonce

	//if (rece_queue_ready_check(spi_id, 500000) == false) applog(LOG_NOTICE, "Check nonce ready timeout!");

	//applog(LOG_WARNING, "Chain %0d leave t1_scanwork\r",cid);

    // TODO: increase write_flag
	if (write_flag[cid] > WRITE_CONFG_TIME) {
		//applog(LOG_NOTICE, "[ccx]write_flag write date!");
		for (i = t1->num_active_chips; i > 0; i--)
		{
			uint8_t c=i;
			struct T1_chip *chip = &t1->chips[i - 1];
			Dragonmint_Log_Save(chip,c-1,cid);
		}

		dragonmint_log_print(cid, szShowLog[cid], sizeof(szShowLog[0]));
		write_flag[cid] = 0;
	}

	/* in case of no progress, prevent busy looping */
	pthread_cond_signal(&t1->cond);

	/* If we haven't slept at least 10ms we are at risk of polling too
	 * often and being CPU bound. Either the chain is too busy or internal
	 * clock based sleep behaviour may be off so revert to simple usleep. */
	if (slept < 10)
		usleep((10 - slept) * 1000);

	return hashes * 0x100000000ull;
}

static void T1_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	struct T1_chain *t1 = cgpu->device_data;
	char temp[10];
	if (cgpu->temp != 0)
		snprintf(temp, 9, "%2.0fC", cgpu->temp);
	tailsprintf(buf, len, " %2d:%2d/%3d %s",
		    t1->chain_id, t1->num_active_chips, t1->num_cores,
	     cgpu->temp == 0 ? "   " : temp);
}

static struct api_data *T1_api_stats(struct cgpu_info *cgpu)
{
	struct T1_chain *t1 = cgpu->device_data;
	int fan_speed = g_fan_cfg.fan_speed;
	unsigned long long int chipmap = 0;
	struct api_data *root = NULL;
	int i;
	char s[32];

	ROOT_ADD_API(int, "Chain ID", t1->chain_id, false);
	ROOT_ADD_API(int, "Num chips", t1->num_chips, false);
	ROOT_ADD_API(int, "Num cores", t1->num_cores, false);
	ROOT_ADD_API(int, "Num active chips", t1->num_active_chips, false);
	ROOT_ADD_API(int, "Chain skew", t1->chain_skew, false);
	ROOT_ADD_API(double, "Temp max", cgpu->temp_max, false);
	ROOT_ADD_API(double, "Temp min", cgpu->temp_min, false);
	ROOT_ADD_API(int, "Fan duty", fan_speed, true);
//	ROOT_ADD_API(bool, "FanOptimal", g_fan_ctrl.optimal, false);
	ROOT_ADD_API(int, "iVid", t1->iVid, false);
	ROOT_ADD_API(int, "PLL", t1->pll, false);
	ROOT_ADD_API(double, "Voltage Max", s_reg_ctrl.highest_vol[t1->chain_id], false);
	ROOT_ADD_API(double, "Voltage Min", s_reg_ctrl.lowest_vol[t1->chain_id], false);
	ROOT_ADD_API(double, "Voltage Avg", s_reg_ctrl.average_vol[t1->chain_id], false);
	ROOT_ADD_API(bool, "VidOptimal", t1->VidOptimal, false);
	ROOT_ADD_API(bool, "pllOptimal", t1->pllOptimal, false);
	ROOT_ADD_API(bool, "VoltageBalanced", t1->voltagebalanced, false);
	ROOT_ADD_API(int, "Chain num", cgpu->chainNum, false);
	ROOT_ADD_API(double, "MHS av", cgpu->mhs_av, false);
	ROOT_ADD_API(bool, "Disabled", t1->disabled, false);
	for (i = 0; i < t1->num_chips; i++) {
		if (!t1->chips[i].disabled)
			chipmap |= 1 << i;
	}
	sprintf(s, "%Lx", chipmap);
	ROOT_ADD_API(string, "Enabled chips", s[0], true);
	ROOT_ADD_API(double, "Temp", cgpu->temp, false);

	for (i = 0; i < t1->num_chips; i++) {
		sprintf(s, "%02d HW errors", i);
		ROOT_ADD_API(int, s, t1->chips[i].hw_errors, true);
		sprintf(s, "%02d Stales", i);
		ROOT_ADD_API(int, s, t1->chips[i].stales, true);
		sprintf(s, "%02d Nonces found", i);
		ROOT_ADD_API(int, s, t1->chips[i].nonces_found, true);
		sprintf(s, "%02d Nonce ranges", i);
		ROOT_ADD_API(int, s, t1->chips[i].nonce_ranges_done, true);
		sprintf(s, "%02d Cooldown", i);
		ROOT_ADD_API(int, s, t1->chips[i].cooldown_begin, true);
		sprintf(s, "%02d Fail count", i);
		ROOT_ADD_API(int, s, t1->chips[i].fail_count, true);
		sprintf(s, "%02d Fail reset", i);
		ROOT_ADD_API(int, s, t1->chips[i].fail_reset, true);
		sprintf(s, "%02d Temp", i);
		ROOT_ADD_API(int, s, t1->chips[i].temp, true);
		sprintf(s, "%02d nVol", i);
		ROOT_ADD_API(int, s, t1->chips[i].nVol, true);
#if 0
		sprintf(s, "%02d PLL", i);
		ROOT_ADD_API(int, s, t1->chips[i].pll, true);
		sprintf(s, "%02d pllOptimal", i);
		ROOT_ADD_API(bool, s, t1->chips[i].pllOptimal, true);
#endif
	}
	return root;
}

struct device_drv dragonmintT1_drv = {
	.drv_id = DRIVER_dragonmintT1,
	.dname = "DragonmintT1",
	.name = "DT1",
	.drv_detect = T1_detect,
	/* Get a few shares per second for accurate stats. Must match a
	 * resolution in create_job so be at least 1024. */
	.max_diff = 1024,

	.hash_work = hash_driver_work,
	.scanwork = T1_scanwork,
	.get_api_stats = T1_api_stats,
	.get_statline_before = T1_get_statline_before,
};
