#include <stdio.h>
#include <stdint.h>
#include "config.h"

#include "sha2.h"
#include "util.h"

static int n1=1000000;
void sha256test(int n)
{
	char buf[64];
	char hash[32], hash1[32];
	int i;
	strncpy(buf, "1234567890123456789012345678901234567890123456789012345678901234", 64);

	printf("double-sha256 iteration count: %d \n", n);
	uint32_t *p = (uint32_t *)(buf+16);

	for (i=0; i<n; i++)
	{
		sha256(buf, sizeof(buf), hash1);
		sha256(hash1, sizeof(hash1), hash);
		(*p)++;
	}
}

void main()
{
	struct timeval start, end;
	long duration;
	printf("doing 64-byte sha256...");
	gettimeofday(&start, NULL);

	sha256test(n1);

	gettimeofday(&end, NULL);

	duration = (end.tv_sec - start.tv_sec) * 1000000l + (end.tv_usec - start.tv_usec);

	printf("duartion %ld usec,  rate %.2f h/s\n", duration, n1 * 1000000.0 / duration);

}
