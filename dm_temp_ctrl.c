/******************************************************************************
 * Name:		dm_temp_ctrl.c
 * Author:		Duan Hao
 * Create:		20180311
 * Description:	temperature control
 ******************************************************************************/
#include <stdio.h>
#include <stdint.h>

#include "dragonmint_t1.h"

#include "dm_temp_ctrl.h"

/******************************************************************************
 * Macros & Constants
 ******************************************************************************/
#define INVALID_TEMP			(-255)

/******************************************************************************
 * Global variables
 ******************************************************************************/
volatile c_temp_cfg	g_tmp_cfg;					// configs of temperature control
volatile c_temp		g_chain_tmp[MAX_CHAIN_NUM];	// current temperature per chain

volatile int		g_tmp_last_upd_time[MAX_CHAIN_NUM] = {0};

/******************************************************************************
 * Prototypes
 ******************************************************************************/

/******************************************************************************
 * Implementations
 ******************************************************************************/
/******************************************************************************
 * Function:	dm_tempctrl_get_defcfg
 * Description:	get default configs for temerature control
 * Arguments:	p_cfg		temperature configs
 * Return:		none
 ******************************************************************************/
void dm_tempctrl_get_defcfg(c_temp_cfg *p_cfg)
{
	p_cfg->tmp_min		= -40;
	p_cfg->tmp_max		= 125;
	p_cfg->tmp_target	= 75;
	p_cfg->tmp_thr_lo	= 30;
	p_cfg->tmp_thr_hi	= 90;
	p_cfg->tmp_thr_pd	= 100;
	p_cfg->tmp_exp_time	= 2000; // 2s
}


void dm_tempctrl_set(c_temp_cfg *p_cfg)
{
	g_tmp_cfg = *p_cfg;
}

 /******************************************************************************
 * Function:	dm_tempctrl_init
 * Description:	temperature control initializition
 * Arguments:	p_cfg		temperature configs
 * Return:		none
 ******************************************************************************/
void dm_tempctrl_init(c_temp_cfg *p_cfg)
{
	int i;

	// FIXME: add mutex here
	if (NULL == p_cfg) {
		c_temp_cfg cfg;
		dm_tempctrl_get_defcfg(&cfg);  // avoid to pass volatile pointer directly
		g_tmp_cfg = cfg;
	} else
		dm_tempctrl_set(p_cfg);

	for(i = 0; i < MAX_CHAIN_NUM; ++i)
	{
		g_chain_tmp[i].tmp_lo = g_chain_tmp[i].tmp_hi
			= g_chain_tmp[i].tmp_avg = INVALID_TEMP;
	}
}

/******************************************************************************
 * Function:	dm_tempctrl_update_chain_temp
 * Description:	update temperature of single chain
 * Arguments: 	chain_id		chain id
 * Return:		device temperture state
 ******************************************************************************/
uint32_t dm_tempctrl_update_chain_temp(int chain_id)
{
	// do not read temperature unless reaching given time
	int curr_time = get_current_ms();
	if (curr_time - g_tmp_last_upd_time[chain_id] < g_tmp_cfg.tmp_exp_time)
		return TEMP_NORMAL;

	g_tmp_last_upd_time[chain_id] = curr_time;

	// FIXME: add mutex here
	c_temp chain_temp;
	mcompat_get_chain_temp(chain_id, &chain_temp);  // avoid to pass volatile pointer directly
	applog(LOG_DEBUG, "chain%d: Tmax=%d, Tmin=%d, Tavg=%d",
		chain_id, chain_temp.tmp_hi, chain_temp.tmp_lo, chain_temp.tmp_avg);

	if (chain_temp.tmp_hi > g_tmp_cfg.tmp_max || chain_temp.tmp_hi < g_tmp_cfg.tmp_min
	 	|| chain_temp.tmp_lo > g_tmp_cfg.tmp_max || chain_temp.tmp_lo < g_tmp_cfg.tmp_min
	 	|| chain_temp.tmp_avg > g_tmp_cfg.tmp_max || chain_temp.tmp_avg < g_tmp_cfg.tmp_min)
	{
		applog(LOG_ERR, "error temperature ignored: Tmax=%d, Tmin=%d, Tavg=%d",
			chain_temp.tmp_hi, chain_temp.tmp_lo, chain_temp.tmp_avg);
		return TEMP_INVALID;
	}

	g_chain_tmp[chain_id] = chain_temp;

	if (g_chain_tmp[chain_id].tmp_hi >= g_tmp_cfg.tmp_thr_pd)
	{
		// FIXME: need to restart chain
		applog(LOG_ERR, "DANGEROUS TEMPERATURE(%d): power down chain %d",
			g_chain_tmp[chain_id].tmp_hi, chain_id);
		mcompat_chain_power_down(chain_id);
		return TEMP_DANGEROUS;
	}
	else if (g_chain_tmp[chain_id].tmp_hi >= g_tmp_cfg.tmp_thr_hi)
		return TEMP_TOO_HIGH;
	else if (g_chain_tmp[chain_id].tmp_lo < g_tmp_cfg.tmp_thr_lo)
		return TEMP_TOO_LOW;
	else
		return TEMP_NORMAL;
}


/******************************************************************************
 * Function:	dm_tempctrl_update_temp
 * Description:	update temperature of one or more chains
 * Arguments: 	chain_mask		chain id mask
 * Return:		device temperture state
 ******************************************************************************/
void dm_tempctrl_update_temp(uint8_t chain_mask)
{
	int i;

	for (i = 0; i < MAX_CHAIN_NUM; ++i)
	{
		if(chain_mask & (1 << i))
		{
			dm_tempctrl_update_chain_temp(i);
		}
	}
}

