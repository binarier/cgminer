#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <dirent.h>

#include "clover-platform.h"

#define LED_BASE_PATH "/sys/class/leds"

bool clover_led_set(const char *led_name, const char *property, const char *value)
{
    char buf[256];
    snprintf(buf, sizeof(buf), "%s/%s/%s", LED_BASE_PATH, led_name, property);
    return echofile(buf, value);
}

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
    	char input[600];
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

bool clover_eeprom_read(clover_chain_t *chain, clover_eeprom_t *eeprom)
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

bool clover_eeprom_write(clover_chain_t *chain, clover_eeprom_t *eeprom)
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

void clover_zero_stats(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	for (int i=0;i<chain->chip_count;i++)
	{
		chain->chips[i].yield_nonces = 0;
	}
}
