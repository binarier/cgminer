#ifndef LIBCLOVER_H
#define LIBCLOVER_H

#include <stdint.h>

typedef struct
{
	uint32_t nonce2:25;
	uint8_t root:6;
	uint8_t valid:1;
}clover_nonce2_t;

typedef struct
{
	uint32_t items;
	uint32_t valid_items;
	clover_nonce2_t *table;

	unsigned char *current_job_id;
	uint32_t current_nonce2;
	struct timeval job_time;

	char *coinbase;
	int coinbase_len;
	int nonce2_offset;
	int n2size;
	int merkles;
	unsigned char **merkle_bin;
}clover_nonce2_ctx_t;


void clover_gen_merkle_root_by_nonce2(clover_nonce2_ctx_t *ctx, uint64_t nonce2, unsigned char *merkle_root);
clover_nonce2_ctx_t *clover_create_nonce2_context(int n);
void clover_update_nonce2_ctx(clover_nonce2_ctx_t *ctx, char *coinbase, int coinbase_len, int nonce2_offset, int n2size, int merkles, unsigned char **merkle_bin);
int clover_gen_nonce2s(clover_nonce2_ctx_t *ctx, uint64_t *n2a, uint64_t *n2b);

#endif
