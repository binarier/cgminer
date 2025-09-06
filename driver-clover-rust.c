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
#include "elist.h"

//struct device_drv rust_drv;

#define RPC_BUFFER_MAX_LEN		(1024 * 1024)
#define RPC_BUFFER_ENDING_LEN	(3)

typedef struct rpc_buffer_list_s {
	pthread_mutex_t lock;
	struct list_head head;
} rpc_buffer_list_t;

typedef struct {
	bool shutdown;
	pthread_t send_thread;
	pthread_cond_t send_cond;
	pthread_mutex_t send_lock;
	pthread_t time_shift_monitor_thread;
	rpc_buffer_list_t buffer_list;

	struct timeval last_scanwork_fail;
	struct timeval last_fetchqueue_fail;

	int core_factor;
} rustdrv_t;

static int rpc_buffer_list_init(rpc_buffer_list_t *list)
{
	int i = 0, count = 3;
	size_t bs = RPC_BUFFER_MAX_LEN;
	struct list_head *pe = NULL;
	int ret = 0;

	mutex_init(&list->lock);

	mutex_lock(&list->lock);

	INIT_LIST_HEAD(&list->head);

	for (i = 0; i < count; i ++) {
		pe = (struct list_head *)malloc(bs);
		if (pe == NULL) {
			ret = -1;
			break;
		}
		list_add(pe, &list->head);
	}

	mutex_unlock(&list->lock);

	return ret;
}

static void rpc_buffer_list_destroy(rpc_buffer_list_t *list)
{
	struct list_head *pe = NULL;

	mutex_lock(&list->lock);

	while (!list_empty(&list->head)) {
		pe = list->head.next;
		list_del(pe);
		free(pe);
	}

	mutex_unlock(&list->lock);

	mutex_destroy(&list->lock);
}

static inline char *rpc_buffer_alloc(rpc_buffer_list_t *list)
{
	struct list_head *pe = NULL;

	mutex_lock(&list->lock);

	if (!list_empty(&list->head)) {
		pe = list->head.next;
		list_del(pe);
	}

	mutex_unlock(&list->lock);

	if (pe == NULL) {
		applog(LOG_WARNING, "Not enough RPC buffer");
	}

	return (char *)pe;
}

static inline void rpc_buffer_free(rpc_buffer_list_t *list, char *buffer)
{
	struct list_head *pe = (struct list_head *)buffer;

	mutex_lock(&list->lock);

	list_add(pe, &list->head);

	mutex_unlock(&list->lock);
}

static inline int rpc_buffer_write_header(char *buf, size_t maxlen, const char *method)
{
	return snprintf(buf, maxlen, "{\"jsonrpc\":\"2.0\",\"id\":0,\"method\":\"%s\",\"params\":", method);
}

static inline int rpc_buffer_write_end(char *buf, size_t maxlen)
{
	return snprintf(buf, maxlen, "%s", "}\n");
}

static json_t *rpc_call_server(const char *buf)
{
	CURL *curl = NULL;
	json_t *json = NULL;

	curl = curl_easy_init();
	if (curl == NULL) {
		applog(LOG_ERR, "curl init failed");
		return NULL;
	}
	json = json_rpc_call2(curl, "http://127.0.0.1:3030", buf);

	curl_easy_cleanup(curl);

	return json;
}

static json_t *rpc_easy_call(const char *method, const char *params)
{
	int n;
	char buf[256];
	char *p = NULL;
	size_t remains;

	remains = sizeof(buf);

	p = buf;
	n = rpc_buffer_write_header(p, remains, method);
	p += n;
	remains -= n;

	n = snprintf(p, remains, "%s", params);
	p += n;
	remains -= n;

	if (remains < RPC_BUFFER_ENDING_LEN) {
		applog(LOG_ERR, "RPC params too long");
		return NULL;
	}

	rpc_buffer_write_end(p, remains);

	return rpc_call_server(buf);
}

static inline int send_work_signal(rustdrv_t *rust)
{
	mutex_lock(&rust->send_lock);

	pthread_cond_signal(&rust->send_cond);

	mutex_unlock(&rust->send_lock);

	return 0;
}

static inline void send_work_wait(rustdrv_t *rust)
{
	struct timespec ts;
	struct timespec tsdiff = {0, 500000000};
	struct timeval now;
	int rc = 0;

	applog(LOG_DEBUG, "send work wait for signal");

	cgtime(&now);
	timeval_to_spec(&ts, &now);
	timeraddspec(&ts, &tsdiff);

	mutex_lock(&rust->send_lock);

	rc = pthread_cond_timedwait(&rust->send_cond, &rust->send_lock, &ts);

	mutex_unlock(&rust->send_lock);

	if (rc == 0) {
		applog(LOG_INFO, "send work signaled");
	}
	else if (rc == ETIMEDOUT) {
		applog(LOG_DEBUG, "send work wait timed out");
	}
}

static void flush_work(struct cgpu_info *cgpu)
{
	rustdrv_t *rust = NULL;

	applog(LOG_WARNING, "flushing server");

	json_t *json = rpc_easy_call("flush", "[]");
	if (!json) {
		applog(LOG_ERR, "flush failed");
		return;
	}

	rust = (rustdrv_t *)cgpu->device_data;
	send_work_signal(rust);

	json_decref(json);
}

static inline bool check_elapsed_seconds(struct timeval *last, int64_t seconds)
{
	int64_t elapsed;
	struct timeval now;
	bool ret = false;

	cgtime(&now);
	elapsed = (int64_t)tdiff(&now, last);

	if (elapsed >= seconds) {
		memcpy(last, &now, sizeof(now));
		ret = true;
	}

	return ret;
}

static void *time_shift_monitor(void *v)
{
	struct timeval last, now;
	int n = 0;
	rustdrv_t *rust = (rustdrv_t *)v;

	RenameThread("TimeShiftMon");

	cgtime(&last);
	while (likely(!rust->shutdown))
	{
		if (++n < 60) {
			cgsleep_ms(1000);
			continue;
		}

		n = 0;

		cgtime(&now);
		double shift = tdiff(&now, &last);

		if (fabs(shift) > 3600) {
			applog(LOG_WARNING, "time shift detected (%.0lfs), zeroing stats", shift);
			zero_stats();
		}

		memcpy(&last, &now, sizeof(last));
	}

	return NULL;
}

static rustdrv_t *rust_drv_init(void)
{
	rustdrv_t *rust = NULL;

	rust = (rustdrv_t *)calloc(sizeof(rustdrv_t), 1);
	if (rust == NULL) {
		return NULL;
	}
	rust->shutdown = false;
	if (pthread_cond_init(&rust->send_cond, NULL) != 0) {
		applog(LOG_ERR, "Failed to init send_cond");
		free(rust);
		return NULL;
	}
	mutex_init(&rust->send_lock);

	if (rpc_buffer_list_init(&rust->buffer_list) != 0) {
		applog(LOG_ERR, "No memory");
		mutex_destroy(&rust->send_lock);
		pthread_cond_destroy(&rust->send_cond);
		free(rust);
		return NULL;
	}

	return rust;
}

static void rust_drv_destroy(rustdrv_t *rust)
{
	rpc_buffer_list_destroy(&rust->buffer_list);

	pthread_cond_destroy(&rust->send_cond);
	mutex_destroy(&rust->send_lock);

	free(rust);
}

static void rust_detect(bool hotplug)
{
	size_t name_size = 200;
	char *device_name = NULL;
	json_t *json = NULL;

	if (hotplug)
		return;

	rustdrv_t *rust = rust_drv_init();
	if (rust == NULL) {
		return;
	}

	device_name = (char *)calloc(1, name_size);
	if (device_name == NULL) {
		rust_drv_destroy(rust);
		return;
	}
	sprintf(device_name, "%s", "unknown");

	while (42) {
		json = rpc_easy_call("device_info", "[]");
		if (json != NULL) {
			break;
		}
		cgsleep_ms(5 * 1000);
	}
	if (json == NULL) {
		applog(LOG_ERR, "get info failed");
		rust_drv_destroy(rust);
		free(device_name);
		return;
	}
	json_t *result = json_object_get(json, "result");
	json_t *name = json_object_get(result, "name");
	strncpy(device_name, json_string_value(name), name_size);
	int device_diff = json_integer_value(json_object_get(result, "device_diff"));
	applog(LOG_WARNING, "Detected: %s / %d", json_string_value(name), device_diff);
	json_t *core_factor = json_object_get(result, "core_factor");
	if (core_factor) {
		rust->core_factor = json_integer_value(core_factor);
	} else {
		rust->core_factor = 4;
	}

	applog(LOG_WARNING, "Core factor: %d", rust->core_factor);

	rust_drv.max_diff = device_diff;
	rust_drv.min_diff = device_diff;

	json_decref(json);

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
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = (rustdrv_t *)cgpu->device_data;

	if (cgpu->shutdown)
		return 0;

	cgsleep_ms(100);

	json_t *json = rpc_easy_call("scanwork", "[]");
	if (!json) {
		if (check_elapsed_seconds(&rust->last_scanwork_fail, 120)) {
			applog(LOG_ERR, "scanwork result failed");
		}
		age_queued_work(cgpu, 60.0);
		cgsleep_ms(500);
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
		if (sub_id >= (1<<VMASK_BITS)) {
			applog(LOG_ERR, "invalid sub_id %u", sub_id);
			continue;
		}
		work->micro_job_id = sub_id;
		memcpy(work->data, &(work->pool->vmask_versions[sub_id]), 4);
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

	age_queued_work(cgpu, 60.0);
	return hashes;
}

static void rust_get_statline_before(char *buf, size_t len, struct cgpu_info *cgpu)
{
	json_t *json = NULL;

	if ((cgpu == NULL) || cgpu->shutdown) {
		return;
	}

	json = rpc_easy_call("device_info", "[]");

	if (!json) {
		return;
	}
	json_t *result = json_object_get(json, "result");
	json_t *name = json_object_get(result, "name");
	json_t *fan_speed_pct = json_object_get(result, "fan_speed_pct");
	json_t *avg_voltage_mv = json_object_get(result, "avg_voltage_mv");
	json_t *avg_temp_c = json_object_get(result, "avg_temp_c");
	tailsprintf(buf, len, "%s %.1lf%% %.1lfmV %.1lfC",
		json_string_value(name),
		json_real_value(fan_speed_pct),
		json_real_value(avg_voltage_mv),
		json_real_value(avg_temp_c)
	);
	json_decref(json);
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
	json_t *json = NULL;
	struct thr_info *thr = arg;
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = (rustdrv_t *)cgpu->device_data;
	int avail = 0;
	char *buf = NULL;
	int remains;

	RenameThread("WSender");

	json = rpc_easy_call("flush", "[]");
	if (json != NULL) {
		json_decref(json);
		json = NULL;
	}

	while (likely(!rust->shutdown)) {
		if (avail == 0) {
			json = rpc_easy_call("queue_available", "[]");
			if (!json) {
				if (check_elapsed_seconds(&rust->last_fetchqueue_fail, 120)) {
					applog(LOG_ERR, "fetch queue_available failed");
				}
				cgsleep_ms(3000);
				continue;
			}
			avail = json_integer_value(json_object_get(json, "result"));
			json_decref(json);
			json = NULL;
		}

		if (avail <= 0) {
			send_work_wait(rust);
			continue;
		}

		buf = rpc_buffer_alloc(&rust->buffer_list);
		if (buf == NULL) {
			applog(LOG_ERR, "Failed to alloc buffer to send works");
			cgsleep_ms(100);
			continue;
		}

		int len = MIN(100, avail);
		avail -= len;
		char *p = buf;
		p += rpc_buffer_write_header(buf, RPC_BUFFER_MAX_LEN, "sendwork");
		p += sprintf(p, "[[");

		for (int i=0; i<len; i++) {
			struct work *work = NULL;

			if (unlikely(rust->shutdown)) {
				break;
			}

			work = get_work(thr, thr->id);
			add_queued(thr->cgpu, work);

			cgtime(&(work->tv_work_start));

			char *data = bin2hex(work->data + 64, 12);
			if (i > 0) {
				p += sprintf(p, ",");
			}
			p += sprintf(p, "{ \"work_id\" : %d, \"data_hex\" : \"%s\", \"midstate_hex\" : [",
				work->id,
				data
			);
			free(data);

			for (int j=0;j<rust->core_factor;j++) {
				char *hex = bin2hex(work->midstates[j], 32);
				if (j > 0) {
					p += sprintf(p, ",");
				}
				p += sprintf(p,"\"%s\"", hex);
				free(hex);
			}
			p += sprintf(p, "]}");
		}
		p += sprintf(p, "]]");

		remains = RPC_BUFFER_MAX_LEN - (p - buf) - 1;

		if (unlikely(remains < RPC_BUFFER_ENDING_LEN)) {
			applog(LOG_ERR, "Buffer not long enough for works");
			rpc_buffer_free(&rust->buffer_list, buf);
			cgsleep_ms(1000);
			continue;
		}
		if (unlikely(rust->shutdown)) {
			rpc_buffer_free(&rust->buffer_list, buf);
			continue;
		}

		rpc_buffer_write_end(p, remains);

		json = rpc_call_server(buf);
		rpc_buffer_free(&rust->buffer_list, buf);
		if (!json) {
			applog(LOG_ERR, "send work failed");
			cgsleep_ms(1000);
			continue;
		}
		json_decref(json);
	}

	return NULL;
}

static bool rust_thread_init(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = cgpu->device_data;

	pthread_create(&rust->send_thread, NULL, work_sender, thr);

	pthread_create(&rust->time_shift_monitor_thread, NULL, time_shift_monitor, rust);

	return true;
}

static void rust_thread_shutdown(struct thr_info *thr)
{
	struct cgpu_info *cgpu = thr->cgpu;
	rustdrv_t *rust = cgpu->device_data;

	rust->shutdown = true;

	pthread_join(rust->send_thread, NULL);
	pthread_join(rust->time_shift_monitor_thread, NULL);

	rust_drv_destroy(rust);

	applog(LOG_WARNING, "%s: shutdown", cgpu->name);
}

static void clover_identify(__maybe_unused struct cgpu_info *cgpu)
{
	json_t *json = rpc_easy_call("identify", "[]");
	if (json != NULL) {
		json_decref(json);
		json = NULL;
	}
}

struct device_drv rust_drv = {
	.drv_id = DRIVER_rust,
	.dname = "RUST",
	.name = "RUST",
	.drv_detect = rust_detect,
	.hash_work = hash_driver_work,
	.scanwork = rust_scanwork,
	.flush_work = flush_work,
	.get_statline_before = rust_get_statline_before,
	.thread_init = rust_thread_init,
	.thread_shutdown = rust_thread_shutdown,
	// .zero_stats = clover_zero_stats,
	.get_api_stats = clover_api_stats,
	.identify_device = clover_identify,
};
