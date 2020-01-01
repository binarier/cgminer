#include <errno.h>

#include "clover-platform.h"

#define FAN_CONTROL_PWM_FREQ 25000
#define FAN_CONTROL_PERIOD_NS (1000000000ul / FAN_CONTROL_PWM_FREQ)

int opt_clover_fan_control_interval_ms = 200;
int opt_clover_fan_speed_sample_interval_ms = 500;
int opt_clover_fan_error_max_ms = 3000;
int opt_clover_fan_min = 0;

bool clover_hard_pwm_init(int pwmchip, int pwmid)
{
	char buf[200], val[100], chip[100];
	sprintf(chip, "/sys/class/pwm/pwmchip%d", pwmchip);
	sprintf(buf, "%s/pwm%d", chip, pwmid);
	if (access(buf, F_OK))
	{
		char file[200];
		sprintf(file, "%s/export", chip);
		//export hard pwm
		sprintf(buf, "%d", pwmid);
		if (!echofile(file, buf))
			return false;
		usleep(100 * 1000);
	}
	sprintf(buf, "%s/pwm%d/polarity", chip, pwmid);
	if (!echofile(buf, "normal"))
		return false;

	sprintf(buf, "%s/pwm%d/period", chip, pwmid);
	sprintf(val, "%lu", FAN_CONTROL_PERIOD_NS);
	if (!echofile(buf, val))
		return false;
	sprintf(buf, "%s/pwm%d/duty_cycle", chip, pwmid);
	if (!echofile(buf, "0"))
		return false;
	sprintf(buf, "%s/pwm%d/enable", chip, pwmid);
	if (!echofile(buf, "1"))
		return false;
	return true;
}

bool clover_hard_pwm_set(int pwmchip, int pwmid, float duty_cycle_percent)
{
	char buf[200], val[100];
	int duty_cycle_ns = duty_cycle_percent / 100 * FAN_CONTROL_PERIOD_NS;

	sprintf(buf, "/sys/class/pwm/pwmchip%d/pwm%d/duty_cycle", pwmchip, pwmid);
	sprintf(val, "%d", duty_cycle_ns);
	if (!echofile(buf, val))
		return false;
	return true;
}


static bool clover_fan_speed_get(char *filepath, uint64_t *fan_speed, int fan_count)
{
	char buf[200];
	char *t, *s;
	uint64_t value;
	int index = 0;
	int ret;

	const char *delim = " \t\r\n";

	if (!fan_speed || (fan_count == 0))
	{
		return false;
	}

	if (!file_readall(filepath, buf, sizeof(buf), NULL))
	{
		applog(LOG_ERR, "failed to read '%s'.", filepath);
		return false;
	}

	t = strtok_r(buf, delim, &s);

	while (t)
	{
		ret = sscanf(t, "%lu", &value);
		if (ret != 1)
		{
			applog(LOG_ERR, "The file content of '%s' is corrupted.", filepath);
			return false;
		}
		fan_speed[index] = value;
		index++;

		if (index >= fan_count)
		{
			break;
		}

		t = strtok_r(NULL, delim, &s);
	}

	if (index != fan_count)
	{
		applog(LOG_ERR, "Not enough numbers in the %s.", filepath);
		return false;
	}

	return true;
}

bool fan_speed_is_low(clover_fan_control_t *fan)
{
	int i;

	for (i = 0; i < fan->fan_count; i++)
	{
		if (fan->fan_speed[i] < opt_clover_fan_speed_threshold)
		{
			return true;
		}
	}

	return false;
}

bool clover_fan_percent(clover_fan_control_t *fan, float percent)
{
	float p = percent;
	if (fan->inversed_polarity)
		p = 100 - p;
	return clover_hard_pwm_set(fan->pwm_chip, fan->pwm_id, p);
}

static void *fan_speed_sample_thd(void *argv)
{
	uint64_t *p0, *p1, *s;
	clover_fan_control_t *fan = argv;
	int index;
	int urgent;
	int dump = 0;

	RenameThreadF("fan_spd_thd");

	p0 = calloc(sizeof(uint64_t), fan->fan_count);
	p1 = calloc(sizeof(uint64_t), fan->fan_count);

	clover_fan_speed_get(fan->speed_counter, p0, fan->fan_count);

	while (!fan->exit)
	{
		cgsleep_ms(opt_clover_fan_speed_sample_interval_ms);
		clover_fan_speed_get(fan->speed_counter, p1, fan->fan_count);

		urgent = 0;

		for (int i = 0; i < fan->fan_count; i++)
			fan->fan_speed[i] = (int)((p1[i] - p0[i]) * (1000.0 / opt_clover_fan_speed_sample_interval_ms) * 60 / (fan->magnatic_poles / 2));

		if (fan_speed_is_low(fan))
		{
			urgent = 1;
		}

		s = p0;
		p0 = p1;
		p1 = s;

		if (urgent)
		{
			for (int i = 0; i < fan->fan_count; i++)
			{
				applog(LOG_ERR, "fan%d: %d rpm", i, fan->fan_speed[i]);
			}
		}
		else if ((dump++ % 100) == 0)
		{
			for (int i = 0; i < fan->fan_count; i++)
			{
				applog(LOG_ERR, "fan%d: %d rpm", i, fan->fan_speed[i]);
			}
		}
	}

	return NULL;
}


bool clover_fan_speed_is_low(clover_fan_control_t *fan)
{
	int i;

	for (i = 0; i < fan->fan_count; i++)
	{
		if (fan->fan_speed[i] < opt_clover_fan_speed_threshold)
		{
			applog(LOG_ERR, "low fan speed of fan %d.%d", fan->pwm_chip, fan->pwm_id);
			return true;
		}
	}

	return false;
}

static void *clover_fan_control(void *argv)
{
    float last_tmp = 0;
    int last_pwm = 0;
    clover_fan_control_t *fan = argv;
    unsigned int c = 0;
    uint64_t t = 0;
	int fan_error_max = opt_clover_fan_error_max_ms;

	RenameThreadF("fan_ctrl_%d.%d", fan->pwm_chip, fan->pwm_id);

	fan_error_max /= fan->pid.SampleTime;

	while (!fan->exit)
    {
    	float min = 9999, max = 0;
		//get temp
    	int count = 0;
    	float sum = 0;

		cgsleep_ms(fan->pid.SampleTime);

		if (!fan->pid.inAuto)
			continue;

		for (clover_chain_t **p = fan->chains; *p; p++)
		{
			clover_chain_t *chain = *p;
			float chain_temp = 0;
			int chain_count = 0;

			if (!chain->enabled)
				continue;

			if (t % 100 == 0)
			{
				// maintain chip temp updating when network down and scanwork function blocked
				float sum_temp = 0;
				float max_temp = -999;
				float min_temp = 999;
				for (int j=0; j<chain->chip_count; j++)
				{
					clover_chip_t *chip = &chain->chips[j];

					clover_get_temp(chain->spi_fd, chip->id, &chip->temp, chip->temp_offset, 4);

					sum_temp += chip->temp;
					max_temp = MAX(chip->temp, max_temp);
					min_temp = MIN(chip->temp, min_temp);
				}
				chain->avg_temp = sum_temp / chain->chip_count;
				chain->min_temp = min_temp;
				chain->max_temp = max_temp;
			}

			sum += chain->avg_temp;
			if (chain->avg_temp > max)
				max = chain->avg_temp;
			if (chain->avg_temp < min)
				min = chain->avg_temp;
			count++;
		}

		if (count)
		{
			//avg
			fan->pid.myInput = sum / count;

			if (max > opt_clover_target_temp * 1.3)
				fan->pid.myInput = max;
			PID_Compute(&fan->pid);
		}
		int pwm = (int)fan->pid.myOutput;
		int temp = (int)fan->pid.myInput;

		if (!clover_fan_percent(fan, fan->pid.myOutput))
			applog(LOG_WARNING, "[fan-%d] set fan pwm failed:%s", fan->pwm_id, strerror(errno));

		if (temp != last_tmp || pwm != last_pwm)
		{
			if (c++ % 50 == 0)
				applog(LOG_WARNING, "[fan-%d]: %s average temp:%.2f, PWM:%.2f%%", fan->pwm_id, temp > opt_clover_target_temp * 1.3 ?"OVERHEAT":"",  fan->pid.myInput, fan->pid.myOutput);
			last_tmp = temp;
			last_pwm = pwm;
		}

		t++;

    }

    clover_fan_percent(fan, 100);

    return NULL;
}

bool clover_fan_init(clover_fan_control_t fans[], int count)
{
	for (int i = 0; i<count; i++)
	{
		clover_fan_control_t *fan = &fans[i];
		if (!clover_hard_pwm_init(fan->pwm_chip, fan->pwm_id))
		{
			applog(LOG_ERR, "fan control %d init failed, exited.", i);
			return false;
		}

		if (!clover_fan_percent(fan, 100))
		{
			applog(LOG_ERR, "fan control %d init failed, exited.", i);
			return false;
		}

	    PID_init(&fan->pid, fan->pid_p, fan->pid_i, fan->pid_d, PID_Direction_Reverse);
	    PID_SetMode(&fan->pid, PID_Mode_Manual);	//use default output until set to automatic
	    PID_SetOutputLimits(&fan->pid, opt_clover_fan_min, 100);
	    PID_SetSampleTime(&fan->pid, opt_clover_fan_control_interval_ms);
	    fan->pid.mySetpoint = opt_clover_target_temp;

		if (pthread_create(&fan->control_thread, NULL, clover_fan_control, fan))
		{
			applog(LOG_ERR, "failed to init fan control thread %d:%s", i, strerror(errno));
			return false;
		}

		if (pthread_create(&fan->speed_thread, NULL, fan_speed_sample_thd, fan))
		{
			applog(LOG_ERR, "failed to init fan speed sample thread %s", strerror(errno));
			return false;
		}
	}

	return true;
}

bool clover_fan_shutdown(clover_fan_control_t *fan)
{
	fan->exit = true;
	if (fan->speed_thread)
		pthread_join(fan->speed_thread, NULL);
	if (fan->control_thread)
		pthread_join(fan->control_thread, NULL);
	return true;
}
