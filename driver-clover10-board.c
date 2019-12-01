#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <dirent.h>

#include "miner.h"
#include "logging.h"
#include "driver-clover10.h"

#define CLOVER10_FAN_CONTROL_PERIOD_NS (1000000l / opt_clover_fan_pwm_khz)

int opt_clover_fan_pwm_khz = 25;

//TODO to be configured
static int pwm_chip = 0;

bool clover_read_board_temp(clover_chain_t *chain, float *temp)
{
	bool ret;
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/hwmon", chain->i2c_bus, chain->board_temp_addr);

    struct dirent **namelist;
    int n;
    n = scandir(buf, &namelist, NULL, alphasort);
    if (n < 0)
    {
    	applog(LOG_WARNING, "dir %s scan failed", buf);
    	return false;
    }
    else
    {
    	char input[200];
    	if (n < 3)
    	{
    		applog(LOG_WARNING, "hwmon file not found");
    	}
    	else
    	{
        	sprintf(input, "%s/%s/temp1_input", buf, namelist[2]->d_name);
    	}
    	while (n--)
    		free(namelist[n]);
        free(namelist);

        ssize_t s;
    	if (!file_readall(input, buf, sizeof(buf), &s))
    	{
    		applog(LOG_ERR, "read temp sensor %s failed", input);
    		return false;
    	}
    	buf[s] = 0;
    	*temp = strtof(buf, NULL) / 1000;
    }

	return true;
}

bool clover10_eeprom_read(clover_chain_t *chain, clover10_eeprom_t *eeprom)
{
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);
	int n;
	if (!file_readall(buf, (char *)eeprom, sizeof(*eeprom), NULL))
	{
		applog(LOG_WARNING, "failed to read eeprom data");
		return false;
	}

	crc crc8 = crcFast((unsigned char *)eeprom, sizeof(*eeprom)-1);

	if (crc8 != eeprom->crc8)
	{
		applog(LOG_WARNING, "eeprom crc8 not valid");
		return false;
	}

	if (eeprom->magic != CLOVER10_EEPROM_MAGIC)
	{
		applog(LOG_WARNING, "eeprom magic byte not valid");
		return false;
	}

	//TODO verify version

	return true;
}

bool clover10_eeprom_write(clover_chain_t *chain, clover10_eeprom_t *eeprom)
{
	char buf[200];
	sprintf(buf, "/sys/bus/i2c/devices/%d-%04x/eeprom", chain->i2c_bus, chain->eeprom_addr);
	eeprom->magic = CLOVER10_EEPROM_MAGIC;
	eeprom->version = CLOVER10_EEPROM_VERSION;
	eeprom->crc8 = crcFast((unsigned char *)eeprom, sizeof(*eeprom)-1);

	if (!file_writeall(buf, (char *)eeprom, sizeof(*eeprom)))
	{
		applog(LOG_WARNING, "failed to write eeprom data");
		return false;
	}
	return true;
}

bool clover_fan_percent(clover_fan_control_t *fan, float percent)
{
	float p = percent;
	if (fan->inversed_polarity)
		p = 100 - p;
	return fan->soft_pwm ?
		clover_soft_pwm_set(fan->pwm_gpio, p):
		clover_hard_pwm_set(fan->pwm_gpio, p);
}


bool clover_soft_pwm_init(int gpio)
{
	char buf[200], val[100];
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d", gpio);
	if (access(buf, F_OK))
	{
		//export soft pwm
		sprintf(buf, "%d", gpio);
		if (!echofile("/sys/class/soft_pwm/export", buf))
			return false;
		usleep(100 * 1000);
	}
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/period_ns", gpio);
	sprintf(val, "%d", CLOVER10_FAN_CONTROL_PERIOD_NS);
	if (!echofile(buf, val))
		return false;
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/duty_cycle_ns", gpio);
	if (!echofile(buf, "0"))
		return false;
	return true;
}

bool clover_soft_pwm_set(int gpio, float duty_cycle_percent)
{
	char buf[200], val[100];
	int duty_cycle_ns = duty_cycle_percent / 100 * CLOVER10_FAN_CONTROL_PERIOD_NS;
	sprintf(buf, "/sys/class/soft_pwm/pwm-%d/duty_cycle_ns", gpio);
	sprintf(val, "%d", duty_cycle_ns);
	if (!echofile(buf, val))
		return false;
	return true;
}

bool clover_hard_pwm_init(int pwm)
{
	char buf[200], val[100], chip[100];
	sprintf(chip, "/sys/class/pwm/pwmchip%d", pwm_chip);
	sprintf(buf, "%s/pwm%d", chip, pwm);
	if (access(buf, F_OK))
	{
		char file[200];
		sprintf(file, "%s/export", chip);
		//export hard pwm
		sprintf(buf, "%d", pwm);
		if (!echofile(file, buf))
			return false;
		usleep(100 * 1000);
	}
	sprintf(buf, "%s/pwm%d/polarity", chip, pwm);
	if (!echofile(buf, "normal"))
		return false;

	sprintf(buf, "%s/pwm%d/period", chip, pwm);
	sprintf(val, "%d", CLOVER10_FAN_CONTROL_PERIOD_NS);
	if (!echofile(buf, val))
		return false;
	sprintf(buf, "%s/pwm%d/duty_cycle", chip, pwm);
	if (!echofile(buf, "0"))
		return false;
	sprintf(buf, "%s/pwm%d/enable", chip, pwm);
	if (!echofile(buf, "1"))
		return false;
	return true;
}

bool clover_hard_pwm_set(int pwm, float duty_cycle_percent)
{
	char buf[200], val[100];
	int duty_cycle_ns = duty_cycle_percent / 100 * CLOVER10_FAN_CONTROL_PERIOD_NS;

	sprintf(buf, "/sys/class/pwm/pwmchip%d/pwm%d/duty_cycle", pwm_chip, pwm);
	sprintf(val, "%d", duty_cycle_ns);
	if (!echofile(buf, val))
		return false;
	return true;
}


bool clover_fan_speed_get(uint64_t *fan_speed, int fan_count)
{
	char buf[200];
	char *t, *s;
	uint64_t value;
	int index = 0;
	int ret;

	const char *filepath = "/dev/gpio-counter";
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
