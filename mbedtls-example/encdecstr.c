/*
    A encryption/decryption tool
*/

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <mbedtls/entropy.h>
#include <mbedtls/ctr_drbg.h>

int enc(const unsigned char *in, size_t inLen, unsigned int *out)
{
    int ret = 0, i;
    char *pers = "there is a bunch of birds in the sky";
    
    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context ctr_drbg;

    mbedtls_ctr_drbg_init( &ctr_drbg );
    mbedtls_entropy_init( &entropy );

    ret = mbedtls_ctr_drbg_seed(&ctr_drbg, mbedtls_entropy_func, &entropy, (const unsigned char *)pers, strlen(pers));
    if (ret != 0) {
        printf("Failed\nmbedtls_ctr_drbg_seed returned %d\n", ret);
        goto exit;
    }

    mbedtls_ctr_drbg_set_prediction_resistance(&ctr_drbg, MBEDTLS_CTR_DRBG_PR_OFF);

    ret = mbedtls_ctr_drbg_random(&ctr_drbg, (unsigned char *)out, sizeof(unsigned int) * inLen);
    if (ret != 0) {
        printf("Failed\nmbedtls_ctr_drbg_random returned %d\n", ret);
        goto exit;
    }

    for (i = 0; i < inLen; i ++) {
        int pn = inLen - i - 1;
        int bn = i % 4;

        unsigned int d = ~in[i] << (bn * 8);
        unsigned int mask = 0xFF << (bn * 8);
        
        out[pn] &= ~mask;
        out[pn] |= d & mask;
    }

exit:
    mbedtls_ctr_drbg_free(&ctr_drbg);
    mbedtls_entropy_free(&entropy);

    return ret;
}

int dec(const unsigned int *in, size_t inLen, unsigned char *out)
{
    int i;
    
    for (i = 0; i < inLen; i ++) {
        int pn = inLen - i - 1;
        int bn = pn % 4;

        unsigned int d = in[i];
        d >>= bn * 8;
        unsigned int byte = d & 0xFFFFFFFF;

        out[pn] = (unsigned char)byte;
        out[pn] = ~out[pn];
    }

    return 0;
}

void usage(const char *name)
{
    printf("Encrypt string\n");
    printf("Usage\n");
    printf("%s <STRING>\n\n", name);
}

int main(int argc, char** argv)
{
    unsigned int *cipher;
    char *plain;
    size_t len;
    int i, ret;
    
    if (argc != 2) {
        usage(argv[0]);
        exit(1);
    }

    len = strlen(argv[1]);

    cipher = malloc(sizeof(unsigned int) * len);
    plain = malloc(len + 1);

    memset(plain, 0, len + 1);
    
    ret = enc(argv[1], len, cipher);
    if (ret != 0) {
        exit(1);
    }

    printf("Enc:\n");

    for (i = 0; i < len; i ++) {
        printf("0x%08x", cipher[i]);
        if (i < len - 1) {
            printf(",");
        }
        if (((i + 1) % 4) == 0) {
            printf("\n");
        }
        else {
            printf(" ");
        }
    }

    ret = dec(cipher, len, plain);

    printf("\nDec(byte):\n");
    for (i = 0; i < len; i ++) {
        printf("%02x", plain[i]);
        if (i < len - 1) {
            printf(", ");
        }
    }

    printf("\nDec(char):\n");
    for (i = 0; i < len; i ++) {
        printf("%c", plain[i]);
    }

    printf("\n");

    free(cipher);
    free(plain);
    
    return 0;
}

