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
#include <math.h>
#include <dirent.h>
#include <curl/curl.h>

#include "config.h"

#include "logging.h"
#include "miner.h"
#include "spi-context.h"
#include "util.h"
#include "sha2.h"

//struct device_drv rust_drv;

typedef struct {
	CURL *curl;
	// flush会在不同的线程里使用，有并发问题
	CURL *flush_curl;
	pthread_mutex_t flush_mutex;
	int avail;

	pthread_t send_thread;
} rustdrv_t;

static void _log(int prio, const char *fmt, ...) {
	if (opt_debug || prio != LOG_DEBUG) {
		if (use_syslog || opt_log_output || prio <= opt_log_level) {
			char tmp42[LOGBUFSIZ];
			va_list args;
			va_start(args, fmt);
			vsnprintf(tmp42, sizeof(tmp42), fmt, args);
			va_end(args);
			_applog(prio, tmp42, false);
		}
	}
}

static json_t *call_server(CURL *curl, const char *method, const char *params) {
	char buf[1024 * 1024];
	sprintf(buf, "{\"jsonrpc\": \"2.0\", \"id\": 0, \"method\": \"%s\", \"params\": %s}\n", method, params);

	json_t *json = json_rpc_call2(curl, "http://127.0.0.1:3030", buf);

	return json;
}

static void flush_work(struct cgpu_info *cgpu)
{
	rustdrv_t *rust = cgpu->device_data;
	applog(LOG_WARNING, "flushing server");

	pthread_mutex_lock(&rust->flush_mutex);
	json_t *json = call_server(rust->flush_curl, "flush", "[]");
	pthread_mutex_unlock(&rust->flush_mutex);
	if (!json) {
		applog(LOG_ERR, "flush failed");
		return;
	}
	json_decref(json);
}

static void rust_detect(bool hotplug)
{
	if (hotplug)
		return;

	cgsleep_ms(100);

	static char device_name[200] = "unknown";
	CURL *curl = curl_easy_init();

	json_t *json = call_server(curl, "device_info", "[]");
	if (!json) {
		applog(LOG_ERR, "get info failed");
		return;
	}
	json_t *result = json_object_get(json, "result");
	json_t *name = json_object_get(result, "name");
	strncpy(device_name, json_string_value(name), sizeof(device_name));
	int device_diff = json_integer_value(json_object_get(result, "device_diff"));
	applog(LOG_WARNING, "result:%s / %d", json_string_value(name), 	device_diff);

	rust_drv.max_diff = device_diff;
	rust_drv.min_diff = device_diff;

	json_decref(json);

	rustdrv_t *rust = calloc(sizeof(rustdrv_t), 1);
	rust->curl = curl;
	pthread_mutex_init(&rust->flush_mutex, NULL);
	rust->flush_curl = curl_easy_init();

	//create cgpu for the chip
	struct cgpu_info *cgpu = calloc(sizeof(struct cgpu_info), 1);
	cgpu->drv = &rust_drv;
	cgpu->name = device_name;
	cgpu->threads = 1;
	cgpu->device_data = rust;
	add_cgpu(cgpu);

	return;
}


static int64_t rust_scanwork(struct thr_info *thr)
{

	static uint8_t subid_table[] = {0, 2, 4, 8};
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = cgpu->device_data;

	if (cgpu->shutdown)
		return 0;

	cgsleep_ms(100);

	json_t *json = call_server(rust->curl, "scanwork", "[]");
	if (!json) {
		applog(LOG_ERR, "scanwork result failed");
		return 0;
	}

	int64_t hashes = 0;
	json_t *results = json_object_get(json, "result");
	for (int i=0;i<json_array_size(results);i++) {
		json_t *item = json_array_get(results, i);
		uint32_t work_id = json_integer_value(json_object_get(item, "work_id"));
		uint32_t sub_id = json_integer_value(json_object_get(item, "sub_id"));
		uint32_t nonce = json_integer_value(json_object_get(item, "nonce"));
		uint32_t ntime = json_integer_value(json_object_get(item, "ntime"));

		struct work *work = find_queued_work_byid(cgpu, work_id);
		if (!work) {
			applog(LOG_WARNING, "workid %d not found", work_id);
			continue;
		}
		work->micro_job_id = subid_table[sub_id];
		memcpy(work->data, &(work->pool->vmask_001[work->micro_job_id]), 4);
		set_work_ntime(work, ntime);
		if (!test_nonce_diff(work, nonce, work->device_diff))	//TODO diff
		{
			uint64_t *hash64 = (uint64_t *)(work->hash + 24);
			applog(LOG_WARNING, "low diff nonce received, got hash (64-bit MSB): [%"PRIX64"], %02x-%02x-%08x-%08x",
					le64toh(*hash64),
					work_id,
					sub_id,
					nonce,
					ntime);
			inc_hw_errors(thr);
			// clover_dump_work(work);
		}
		else if (!submit_nonce(thr, work, nonce))
		{
			applog(LOG_WARNING, "invalid nonce , %02x-%02x-%08x-%08x",
				work_id,
				sub_id,
				nonce,
				ntime);
			inc_hw_errors(thr);
		}
		else
		{
			//applog(LOG_WARNING, "Submitted result [%02x-%02x-%08x-%08x] of diff %d", work_id, sub_id, nonce, ntime, (int)share_diff(work));
			hashes += ((int64_t)work->device_diff) << 32;
		}
	}
	json_decref(json);

	age_queued_work(cgpu, 3600.0);
	return hashes;
}

static void fpga_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	// clover_chain_t *chain = cgpu->device_data;

	// tailsprintf(buf, len, "%s %d D%d T%d R%d",
	// 	chain->name,
	// 	chain->chip_count,
	// 	opt_clover_device_diff,
	// 	chain->chips->txfifo,
	// 	chain->chips->rxfifo
	// 	);
}

static struct api_data *clover_api_stats(struct cgpu_info *cgpu)
{
    struct api_data *root = NULL;
    // clover_chain_t *chain = (clover_chain_t *)cgpu->device_data;
    // char *enabled;
	// char buffer[16];

    // if (chain->enabled)
    //     enabled = "Y";
    // else
    //     enabled = "N";
    // root = api_add_string(root, "Chain Enabled", true, true);

    // root = api_add_string(root, "Chain Enabled", enabled, true);
    // root = api_add_int(root, "Chip Count", &chain->chip_count, false);
    // root = api_add_int(root, "Device Diff", &opt_clover_device_diff, false);
    // root = api_add_int(root, "Device Freq", &opt_clover_device_freq, false);
    // root = api_add_temp(root, "Temp Avg", &chain->avg_temp, false);
    // root = api_add_volts(root, "Voltage Avg", &chain->avg_voltage_mv, false);

    return root;
}

static void *work_sender(void *arg) {
	struct thr_info *thr = arg;
	rustdrv_t *rust = thr->cgpu->device_data;

	CURL *curl = curl_easy_init();
	int avail = 0;
	char *buf = calloc(1, 1<<20);

	json_t *json = call_server(curl, "flush", "[]");

	while (42) {
		if (avail == 0) {
			json_t *json = call_server(curl, "queue_available", "[]");
			if (!json) {
				applog(LOG_ERR, "fetch queue_available failed");
				cgsleep_ms(3000);
				continue;
			}
			avail = json_integer_value(json_object_get(json, "result"));
			json_decref(json);
		}

		if (avail == 0) {
			cgsleep_ms(500);
			continue;
		}

		int len = MIN(100, avail);
		avail -= len;
		char *p = buf;
		p += sprintf(p, "[[");

		applog(LOG_WARNING, "sending %d works", len);
		for (int i=0; i<len; i++) {
			struct work *work = get_work(thr, thr->id);
			add_queued(thr->cgpu, work);
			char *m[4];
		
			cgtime(&(work->tv_work_start));

			for (int j=0;j<ARRAY_SIZE(m);j++) {
				m[j] = bin2hex(work->midstates[j], 32);
			}
			char *data = bin2hex(work->data, sizeof(work->data));
			if (i > 0)
				p += sprintf(p, ",");
			p += sprintf(p, "{ \"work_id\" : %d, \"midstate_hex\" : [\"%s\", \"%s\", \"%s\", \"%s\"], \"data_hex\" : \"%s\"}",
				work->id, 
				m[0],
				m[1],
				m[2],
				m[3],
				data
			);
			for (int j=0;j<ARRAY_SIZE(m);j++) {
				free(m[j]);
			}
			free(data);
		}
		p += sprintf(p, "]]");

		json_t *json = call_server(curl, "sendwork", buf);
		if (!json) {
			applog(LOG_ERR, "send work failed");
			cgsleep_ms(1000);
			return false;
		}
		json_decref(json);
	}

}

static bool rust_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = cgpu->device_data;

	pthread_create(&rust->send_thread, NULL, work_sender, thr);

	return true;
}


// static bool queue_full(struct cgpu_info *cgpu) {
// 	rustdrv_t *rust = cgpu->device_data;

// 	if (rust->avail <= 0) 
// 	{
// 		json_t *json = call_server(rust->curl, "queue_available", "[]");
// 		if (!json) {
// 			applog(LOG_ERR, "fetch queue_available failed");
// 			cgsleep_ms(3000);
// 			return true;
// 		}
// 		rust->avail = json_integer_value(json_object_get(json, "result"));
// 		json_decref(json);
// 		applog(LOG_WARNING, "sending work: %d", rust->avail);
// 	}

// 	while (rust->avail > 0) {
// 		struct work *work = get_queued(cgpu);

// 		if (!work)
// 			return false;	//try later

// 		char buf[4096];
// 		// send_work(&self, work_id: u32, midstate_hex: Vec<String>, data_hex: String, flush: bool,
// 		char *m[4];
		
// 		for (int j=0;j<ARRAY_SIZE(m);j++) {
// 			m[j] = bin2hex(work->midstates[j], 32);
// 		}
// 		char *data = bin2hex(work->data, sizeof(work->data));
// 		sprintf(buf, "[ %d, [\"%s\", \"%s\", \"%s\", \"%s\"], \"%s\"]",
// 			work->id, 
// 			m[0],
// 			m[1],
// 			m[2],
// 			m[3],
// 			data
// 		);
// 		for (int j=0;j<ARRAY_SIZE(m);j++) {
// 			free(m[j]);
// 		}
// 		free(data);

// 		json_t *json = call_server(rust->curl, "send_work", buf);
// 		if (!json) {
// 			applog(LOG_ERR, "send work failed");
// 			cgsleep_ms(1000);
// 			return false;
// 		}
// 		json_decref(json);
// 		cgtime(&(work->tv_work_start));
// 		// applog(LOG_ERR, "send work: %d", rust->avail);

// 		rust->avail--;
// 	}

// 	return true;
// }

struct device_drv rust_drv = {
	.drv_id = DRIVER_rust,
	.dname = "RUST",
	.name = "RUST",
	.drv_detect = rust_detect,
	// .hash_work = hash_queued_work,
	.hash_work = hash_driver_work,
	.scanwork = rust_scanwork,
	// .queue_full = queue_full,
	.flush_work = flush_work,
	.get_statline_before = fpga_get_statline_before,
	.thread_init = rust_thread_init,
	// .zero_stats = clover_zero_stats,
    .get_api_stats = clover_api_stats,
};
