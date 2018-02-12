#include <stdio.h>
#include <stdint.h>
#include "config.h"

#include "miner.h"
#include "sha2.h"
#include "util.h"
#include "libclover.h"


unsigned char coinbase[200];
char *coinbase_s = "01000000010000000000000000000000000000000000000000000000000000000000000000ffffffff310368bf070004fe20785a04b0df100c0c34da775a00000000000000000a636b706f6f6c0d2f6d696e656420627920636b2fffffffff0273e6ec4e0000000019";
int coinbase_len ;
int nonce2_offset = 62;
int merkles = 12;
int n2size = 8;
unsigned char *merkle_bin[] = {
		 "e62b064399c89a269815dc2472846b8a5d6b037a0c504aba9e6f707a2dba4c86",
		 "31c9443165a11cbecec4b55c66bcdc59c5882ad8b4b3b09dae5c30f73dd40332",
		 "e16eb6f86fad63283b6b24daea18aa8ed0999791ec7d6d6a9b488cc0e93a2d92",
		 "712432e294d1e0862642b20fe8f2bccc0dcd5ef6baf882185ad819d4a6c1ed2e",
		 "14eb95090f23dd29b317502fe3a962ee9ca41d79efd22eb3894d65d228dee36b",
		 "bfa658936e45b81a5abf63b3869e90d7df7184edd0dde640a84718ac815769e7",
		 "78b7ac43b24d6977863d2063e2f00efcd9fac84ce311b63c4a7c67597ecab3c6",
		 "be74e69c3fa6facf85358dba0dbe89092b5f5f75a93faff9ab1d3c52755f2efa",
		 "2553a20944a47d2aff6ded16b6afe454da5d68e7cf438549e419712e3d3ef198",
		 "162b064399c89a269815dc2472846b8a5d6b037a0c504aba9e6f707a2dba4c86",
		 "11c9443165a11cbecec4b55c66bcdc59c5882ad8b4b3b09dae5c30f73dd40332",
		 "116eb6f86fad63283b6b24daea18aa8ed0999791ec7d6d6a9b488cc0e93a2d92",
		 "112432e294d1e0862642b20fe8f2bccc0dcd5ef6baf882185ad819d4a6c1ed2e",
		 "94eb95090f23dd29b317502fe3a962ee9ca41d79efd22eb3894d65d228dee36b",
		 "9fa658936e45b81a5abf63b3869e90d7df7184edd0dde640a84718ac815769e7",
		 "98b7ac43b24d6977863d2063e2f00efcd9fac84ce311b63c4a7c67597ecab3c6",
		 "9e74e69c3fa6facf85358dba0dbe89092b5f5f75a93faff9ab1d3c52755f2efa",
		 "9553a20944a47d2aff6ded16b6afe454da5d68e7cf438549e419712e3d3ef198",
};

static int n1=1000000;
void sha256test(int n)
{
	char buf[64];
	char hash[32], hash1[32];
	int i;
	struct timeval start, end;
	long duration;
	printf("doing 64-byte sha256...");
	gettimeofday(&start, NULL);
	strncpy(buf, "1234567890123456789012345678901234567890123456789012345678901234", 64);

	printf("double-sha256 iteration count: %d \n", n);
	uint32_t *p = (uint32_t *)(buf+16);

	for (i=0; i<n; i++)
	{
		sha256(buf, sizeof(buf), hash1);
		sha256(hash1, sizeof(hash1), hash);
		(*p)++;
	}
	gettimeofday(&end, NULL);

	duration = (end.tv_sec - start.tv_sec) * 1000000l + (end.tv_usec - start.tv_usec);

	printf("duartion %ld usec,  rate %.2f h/s\n", duration, n1 * 1000000.0 / duration);
}

/* Adequate size s==len*2 + 1 must be alloced to use this variant */
void __bin2hex(char *s, const unsigned char *p, size_t len)
{
	int i;
	static const char hex[16] = {'0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'};

	for (i = 0; i < (int)len; i++) {
		*s++ = hex[p[i] >> 4];
		*s++ = hex[p[i] & 0xF];
	}
	*s++ = '\0';
}

char *bin2hex(const unsigned char *p, size_t len)
{
	ssize_t slen;
	char *s;

	slen = len * 2 + 1;
	if (slen % 4)
		slen += 4 - (slen % 4);
	s = calloc(slen, 1);
	__bin2hex(s, p, len);

	return s;
}

static const int hex2bin_tbl[256] = {
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	 0,  1,  2,  3,  4,  5,  6,  7,  8,  9, -1, -1, -1, -1, -1, -1,
	-1, 10, 11, 12, 13, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, 10, 11, 12, 13, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
};


/* Does the reverse of bin2hex but does not allocate any ram */
bool hex2bin(unsigned char *p, const char *hexstr, size_t len)
{
	int nibble1, nibble2;
	unsigned char idx;
	bool ret = false;

	while (*hexstr && len) {
		if (unlikely(!hexstr[1])) {
			fprintf(stderr, "hex2bin str truncated\n");
			return ret;
		}

		idx = *hexstr++;
		nibble1 = hex2bin_tbl[idx];
		idx = *hexstr++;
		nibble2 = hex2bin_tbl[idx];

		if (unlikely((nibble1 < 0) || (nibble2 < 0))) {
			fprintf(stderr, "hex2bin scan failed\n");
			return ret;
		}

		*p++ = (((unsigned char)nibble1) << 4) | ((unsigned char)nibble2);
		--len;
	}

	if (likely(len == 0 && *hexstr == 0))
		ret = true;
	return ret;
}

static void dual_conflict()
{
	struct timeval start, end;
	int k, i;
	uint32_t merkle_root1[8], merkle_root2[8];
	uint32_t *data32;

	int items = (1<<20) * 1600 / sizeof(clover_nonce2_t);

	clover_nonce2_ctx_t *ctx = clover_create_nonce2_context(items);
	if (!ctx)
	{
		fprintf(stderr, "create context failed:%s\n", strerror(errno));
		return;
	}

	clover_update_nonce2_ctx(ctx, coinbase, coinbase_len, nonce2_offset, n2size, merkles, merkle_bin);

	//pre-heat
	for (i=0;i<items;i++)
		ctx->table[i].nonce2 = i;


	for (k=0;k<20;k++)
	{
		gettimeofday(&start, NULL);
		int count;
		uint64_t n2a, n2b;
		count = clover_gen_nonce2s(ctx, &n2a, &n2b);

		gettimeofday(&end, NULL);

		clover_gen_merkle_root_by_nonce2(ctx, n2a, (unsigned char *)merkle_root1);
		clover_gen_merkle_root_by_nonce2(ctx, n2b, (unsigned char *)merkle_root2);
		if (merkle_root1[7] != merkle_root2[7])
		{
			fprintf(stderr, "%d:match failed\n", k);
			break;
		}
		int usec = (end.tv_sec - start.tv_sec) * 1000000 + (end.tv_usec - start.tv_usec);

		printf("%d,%d,%d\n", k, usec, count);

	}
}

static void first_conflict(int mem_m)
{
	struct timeval start, end;
	int k, i;
	uint32_t merkle_root1[8], merkle_root2[8];
	uint32_t *data32;

	fprintf(stderr, "memory size:%d MB\n", mem_m);

	int items = (1<<20) * mem_m / sizeof(clover_nonce2_t);

	clover_nonce2_ctx_t *ctx = clover_create_nonce2_context(items);
	if (!ctx)
	{
		fprintf(stderr, "create context failed:%s\n", strerror(errno));
		return;
	}


	//pre-heat
	fprintf(stderr, "heating memory\n");
	for (i=0;i<items;i++)
		ctx->table[i].nonce2 = i;
	for (k=0;k<50;k++)
	{
		coinbase[0]++;
		clover_update_nonce2_ctx(ctx, coinbase, coinbase_len, nonce2_offset, n2size, merkles, merkle_bin);

		gettimeofday(&start, NULL);
		int count;
		uint64_t n2a, n2b;
		count = clover_gen_nonce2s(ctx, &n2a, &n2b);

		gettimeofday(&end, NULL);

		clover_gen_merkle_root_by_nonce2(ctx, n2a, (unsigned char *)merkle_root1);
		clover_gen_merkle_root_by_nonce2(ctx, n2b, (unsigned char *)merkle_root2);
		if (merkle_root1[7] != merkle_root2[7])
		{
			fprintf(stderr, "%d:match failed\n", k);
			break;
		}
		int usec = (end.tv_sec - start.tv_sec) * 1000000 + (end.tv_usec - start.tv_usec);

		printf("%d,%d,%d\n", k, usec, count);

	}
}

static void exhaust_nonce2(int mem_m, uint32_t max)
{
	struct timeval start, end;
	int k, i;
	uint32_t merkle_root1[8], merkle_root2[8];
	uint32_t *data32;

	fprintf(stderr, "memory size:%d MB\n", mem_m);

	int items = (1<<20) * mem_m / sizeof(clover_nonce2_t);

	clover_nonce2_ctx_t *ctx = clover_create_nonce2_context(items);
	if (!ctx)
	{
		fprintf(stderr, "create context failed:%s\n", strerror(errno));
		return;
	}


	clover_update_nonce2_ctx(ctx, coinbase, coinbase_len, nonce2_offset, n2size, merkles, merkle_bin);

	for (k=0;k<max;k++)
	{

		gettimeofday(&start, NULL);
		int count;
		uint64_t n2a, n2b;
		count = clover_gen_nonce2s(ctx, &n2a, &n2b);

		gettimeofday(&end, NULL);

		clover_gen_merkle_root_by_nonce2(ctx, n2a, (unsigned char *)merkle_root1);
		clover_gen_merkle_root_by_nonce2(ctx, n2b, (unsigned char *)merkle_root2);
		if (merkle_root1[7] != merkle_root2[7])
		{
			fprintf(stderr, "%d:match failed\n", k);
			break;
		}
		int usec = (end.tv_sec - start.tv_sec) * 1000000 + (end.tv_usec - start.tv_usec);

		printf("%d,%d,%d,%08x\n", k, usec, count, ctx->current_nonce2);

	}
}


void main(int argc, char *argv[])
{
	coinbase_len = strlen(coinbase_s) / 2;
	hex2bin(coinbase, coinbase_s, coinbase_len);
	if (argc > 1)
	{
		switch (argv[1][0])
		{
		case 'd':
			dual_conflict();
			break;
		case 'e':
		{
			int mem_m = atoi(argv[2]);
			first_conflict(mem_m);
			break;
		}
		case 'f':
		{
			int mem_m = atoi(argv[2]);
			uint32_t max = (uint32_t)atof(argv[3]);
			exhaust_nonce2(mem_m, max);
			break;
		}
		default:
			sha256test(n1);
		}
	}
}
