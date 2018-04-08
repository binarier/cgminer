#include "miner.h"
#include "sha2.h"

#include "libclover.h"


static void gen_hash(unsigned char *data, unsigned char *hash, int len)
{
	unsigned char hash1[32];

	sha256(data, len, hash1);
	sha256(hash1, 32, hash);
}


void clover_gen_merkle_root_by_nonce2(clover_nonce2_ctx_t *ctx, uint64_t nonce2, unsigned char *merkle_root)
{
	uint64_t nonce2le;
	unsigned char merkle_sha[64];
	unsigned char coinbase[300];
	uint32_t *data32, *swap32;
	int i;
	/* Update coinbase. Always use an LE encoded nonce2 to fill in values
	 * from left to right and prevent overflow errors with small n2sizes */
	nonce2le = htole64(nonce2);
	memcpy(coinbase, ctx->coinbase, ctx->coinbase_len);
	memcpy(coinbase + ctx->nonce2_offset, &nonce2le, ctx->n2size);

	/* Generate merkle root */
	gen_hash(coinbase, merkle_root, ctx->coinbase_len);
	memcpy(merkle_sha, merkle_root, 32);
	for (i = 0; i < ctx->merkles; i++) {
		memcpy(merkle_sha + 32, ctx->merkle_bin[i], 32);
		gen_hash(merkle_sha, merkle_root, 64);
		memcpy(merkle_sha, merkle_root, 32);
	}
	data32 = (uint32_t *)merkle_sha;
	swap32 = (uint32_t *)merkle_root;
	flip32(swap32, data32);
}


clover_nonce2_ctx_t *clover_create_nonce2_context(int n)
{
	clover_nonce2_ctx_t * ret = NULL;

	if (n < (1 << 25))//25-bit addr field need over 32M items (256MB memory) to operate correctly
		return NULL;

	clover_nonce2_t *table = malloc(sizeof(clover_nonce2_t) * n);
	if (!table)
		return NULL;

	ret = calloc(1, sizeof(clover_nonce2_ctx_t));
	ret->items = n;
	ret->table = table;
//	ret->context_flush = true;
	return ret;
}

void clover_update_nonce2_ctx(clover_nonce2_ctx_t *ctx, char *coinbase, int coinbase_len, int nonce2_offset, int n2size, int merkles, unsigned char **merkle_bin,
		unsigned char *header_bin, double sdiff, char *nonce1, char *ntime, char *job_id, char prev_block[32], void *pool)
{
	int i;
	memset(ctx->table, 0, ctx->items * sizeof(clover_nonce2_t));
	if (ctx->coinbase)
		free(ctx->coinbase);
	ctx->coinbase = malloc(coinbase_len);
	memcpy(ctx->coinbase, coinbase, coinbase_len);
	ctx->coinbase_len = coinbase_len;
	ctx->nonce2_offset = nonce2_offset;
	ctx->n2size = n2size;
	ctx->merkles = merkles;
	//store the hashes directly
	if (ctx->merkle_bin)
		free(ctx->merkle_bin);
	ctx->merkle_bin = calloc(merkles, 32);
	for (i=0;i<merkles;i++)
		memcpy(ctx->merkle_bin[i], merkle_bin[i], 32);

	if (header_bin)
		memcpy(ctx->header_bin, header_bin, 112);
	ctx->sdiff = sdiff;

	if (ctx->job_id)
		free(ctx->job_id);
	if (job_id)
		ctx->job_id = strdup(job_id);
	if (ctx->nonce1)
		free(ctx->nonce1);
	if (nonce1)
		ctx->nonce1 = strdup(nonce1);
	if (ctx->ntime)
		free(ctx->ntime);
	if (ntime)
		ctx->ntime = strdup(ntime);
	if (prev_block)
		memcpy(ctx->prev_block, prev_block, sizeof(ctx->prev_block));

	ctx->pool = pool;

	gettimeofday(&ctx->job_time, NULL);

//	ctx->coinbase = coinbase;
//	ctx->merkle_bin = merkle_bin;
	ctx->coinbase_len = coinbase_len;
	ctx->nonce2_offset = nonce2_offset;
	ctx->n2size = n2size;
	ctx->merkles = merkles;

	ctx->current_nonce2 = 0;
}

int clover_gen_nonce2s(clover_nonce2_ctx_t *ctx, uint64_t *n2a, uint64_t *n2b)
{
	uint8_t merkle_root[32];
	int count = 0;
	while (42)
	{
		uint64_t nonce2 = ctx->current_nonce2++;
		count++;

		clover_gen_merkle_root_by_nonce2(ctx, nonce2, merkle_root);

		uint32_t *data32 = (uint32_t *)merkle_root;
		uint32_t root = data32[7];
		uint32_t addr = root % ctx->items;
		clover_nonce2_t *non = &ctx->table[addr];

		if (non->valid)
		{
			uint32_t r = (uint32_t)non->root * ctx->items + addr;
			if (r == root)
			{
				//bingo;
				*n2a = non->nonce2;
				*n2b = nonce2;
				non->valid = 0;
				return count;
			}
			//or discard
		}
		else
		{
			non->root = root / ctx->items;
			non->nonce2 = nonce2 & 0xffffff;
			non->valid = 1;
		}
	}
	//no other way out
	return 0;
}
