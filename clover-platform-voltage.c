#include "clover-platform.h"

int opt_clover_power_timeout_s = 30;
int opt_clover_voltage_sample_interval_ms = 200;

bool clover_voltage_running(voltage_control_t *vc)
{
	return vc->ref_counter > 0;
}

void *clover_voltage_control(void *v)
{
	int timeout;
	voltage_control_t *vc = v;

	RenameThreadF("vol_ctrl_%s", vc->name);

	vc->power->set_timeout(vc->power, opt_clover_power_timeout_s);

	PID_init(&vc->pid, vc->pid_p, vc->pid_i, vc->pid_d, PID_Direction_Direct);

	PID_SetOutputLimits(&vc->pid, vc->min_voltage_mv, vc->max_voltage_mv);

	vc->pid.mySetpoint = vc->boot_setpoint_mv;
	vc->pid.myOutput = vc->boot_output_mv;
	vc->pid.myInput = vc->boot_setpoint_mv;
	PID_SetSampleTime(&vc->pid, opt_clover_voltage_sample_interval_ms);

	PID_SetMode(&vc->pid, PID_Mode_Automatic);

	timeout = opt_clover_power_timeout_s;
	while (--timeout > 0) {
		if (clover_voltage_running(vc)) {
			applog(LOG_NOTICE, "voltage control started");
			break;
		}
		cgsleep_ms(1000);
	}

	uint32_t last_output = 0;
	uint32_t c = 0;
	struct timeval last, now;
	cgtime(&last);

	while (clover_voltage_running(vc))
	{
		float sum_mv = 0;
		int count = 0;

		cgsleep_ms(opt_clover_voltage_sample_interval_ms);

		cgtime(&now);

		//keep alive
		if (tdiff(&now, &last) > opt_clover_power_timeout_s / 2)
		{
			vc->power->get_voltage(vc->power);
			cgtime(&last);
		}

		float current = vc->power->get_current(vc->power);
		if (current > 0)
		{
			vc->power_current = current;
		}

		for (clover_chain_t **p = vc->chains; *p; p++)
		{
			clover_chain_t *chain = *p;

			if (!chain->enabled)
				continue;

			float chain_sum = 0;
			int chain_count = 0;

			for (int row = 0;row<chain->voltage_levels;row++)
			{
				float level_sum = 0;
				int level_count = 0;
				for (int col = 0;col<chain->level_chips;col++)
				{
					int i = row * chain->level_chips + col;

					if (chain->chips[i].voltage == 0)
						continue;

					level_sum += chain->chips[i].voltage;
					level_count++;
				}

				if (level_count)
				{
					chain->level_voltages[row] = level_sum / level_count;
					chain_sum += chain->level_voltages[row];
					chain_count++;
				}
			}
			if (chain_count)
			{
				chain->avg_voltage_mv = chain_sum * 1000 / chain_count;
				sum_mv += chain->avg_voltage_mv;
				count++;
			}
		}
		if (count)
		{
			vc->pid.myInput = sum_mv / count;
			PID_Compute(&vc->pid);

			uint32_t output = vc->pid.myOutput;
			output /= 10;
			output *= 10;

			if (last_output != output)
			{
				vc->power->set_voltage(vc->power, output);
//applog(LOG_WARNING, "set voltage:%d mV, input:%.1f, target:%.1f", output, vc->pid.myInput, vc->pid.mySetpoint);
				cgtime(&last);
				vc->output_voltage_mv = output;
				last_output = output;

			}
		}
	}

	return NULL;
}

int clover_voltage_control_incref(voltage_control_t *vc)
{
	int c;
	pthread_mutex_lock(&vc->ref_mutex);
	c = ++vc->ref_counter;
	pthread_mutex_unlock(&vc->ref_mutex);
applog(LOG_ERR, "inc:%d", c);
	return c;
}

int clover_voltage_control_decref(voltage_control_t *vc)
{
	int c;
	pthread_mutex_lock(&vc->ref_mutex);
	c = --vc->ref_counter;
	pthread_mutex_unlock(&vc->ref_mutex);
applog(LOG_ERR, "dec:%d", c);
	return c;
}

