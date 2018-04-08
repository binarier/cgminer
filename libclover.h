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

	uint32_t current_nonce2;
	struct timeval job_time;
//	bool context_flush;

	unsigned char *coinbase;
	int coinbase_len;
	int nonce2_offset;
	int n2size;
	int merkles;
	//different type with main prog
	unsigned char (*merkle_bin)[32];

	//preserve of pool structure
	unsigned char header_bin[112];
	double sdiff;
	char *ntime;
	char *nonce1;
	char *job_id;
	char prev_block[32];
	void *pool;
}clover_nonce2_ctx_t;


void clover_gen_merkle_root_by_nonce2(clover_nonce2_ctx_t *ctx, uint64_t nonce2, unsigned char *merkle_root);
clover_nonce2_ctx_t *clover_create_nonce2_context(int n);
void clover_update_nonce2_ctx(clover_nonce2_ctx_t *ctx, char *coinbase, int coinbase_len, int nonce2_offset, int n2size, int merkles, unsigned char **merkle_bin,
		unsigned char *header_bin, double sdiff, 	char *nonce1, char *ntime, char *job_id, 	char prev_block[32], void *pool);
int clover_gen_nonce2s(clover_nonce2_ctx_t *ctx, uint64_t *n2a, uint64_t *n2b);

#endif
