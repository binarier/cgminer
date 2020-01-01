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

void clover_zero_stats(struct cgpu_info *cgpu)
{
	clover_chain_t *chain = cgpu->device_data;
	for (int i=0;i<chain->chip_count;i++)
	{
		chain->chips[i].yield_nonces = 0;
	}
}

void clover_dump_work(struct work *work)
{
	applog(LOG_WARNING, "Dumping work, jobid:%d", work->work_index);
	for (int i=0;i<COUNTOF(work->midstates);i++)
	{
		char *hex = bin2hex(work->midstates[i], sizeof(work->midstates[i]));
		applog(LOG_WARNING, "midstates[%d]:%s", i, hex);
		free(hex);
	}
	char *data12 = bin2hex(work->data + 64, 12);
	applog(LOG_WARNING, "data12:%s", data12);
	free(data12);
}
