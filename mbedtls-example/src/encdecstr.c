/*
    A encryption/decryption tool
*/

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include <mbedtls/entropy.h>
#include <mbedtls/ctr_drbg.h>

mbedtls_entropy_context entropy;
mbedtls_ctr_drbg_context ctr_drbg;
char *pers = "there is a bunch of birds in the sky";


int enc(const unsigned char *in, size_t inLen, unsigned int *out)
{
#define RAND_SIZE 64
    int ret = 0, i;
    size_t rlen = 0;
    unsigned char *p = (unsigned char *)out;

    while (rlen < inLen) {
        size_t rsize = inLen - rlen;
        if (rsize > RAND_SIZE) {
            rsize = RAND_SIZE;
        }
        ret = mbedtls_ctr_drbg_random(&ctr_drbg, p, sizeof(unsigned int) * rsize);
        if (ret != 0) {
            printf("Failed\nmbedtls_ctr_drbg_random returned %d\n", ret);
            return ret;
        }
        p += rsize * sizeof(unsigned int);
        rlen += rsize;
    }

    for (i = 0; i < inLen; i ++) {
        int pn = inLen - i - 1;
        int bn = i % 4;

        unsigned int d = ~in[i] << (bn * 8);
        unsigned int mask = 0xFF << (bn * 8);
        
        out[pn] &= ~mask;
        out[pn] |= d & mask;

        out[pn] ^= 0x2e373231;
    }

    return ret;
}

int dec(const unsigned int *in, size_t inLen, unsigned char *out)
{
    int i;
    
    for (i = 0; i < inLen; i ++) {
        int pn = inLen - i - 1;
        int bn = pn % 4;

        unsigned int d = in[i];
        d ^= 0x2e373231;
        d >>= bn * 8;
        unsigned int byte = d & 0xFFFFFFFF;

        out[pn] = (unsigned char)byte;
        out[pn] = ~out[pn];
    }

    return 0;
}

int print_cipher(const int *cipher, size_t len)
{
    int i;
    for (i = 0; i < len; i ++) {
        printf("0x%08x", cipher[i]);
        if (i < len - 1) {
            printf(",");
        }
        if (((i + 1) % 8) == 0) {
            printf("\n");
        }
        else {
            printf(" ");
        }
    }
}

void encdec_file(const char *path)
{
#define CHUNK 4096
    unsigned char buf[CHUNK + 1];
    unsigned int cipher[CHUNK + 1];
    FILE *file;
    size_t nread, ntotal = 0;
    int ret, part = 0;

    file = fopen(path, "r");
    if (!file) {
        printf("Failed to open %s\n", path);
        return;
    }

    printf("Encrypting file %s:\n", path);

    while ((nread = fread(buf, 1, CHUNK, file)) > 0) {

        ret = enc(buf, nread, cipher);
        if (ret == 0) {
            printf("Part %d\n", ++part);
            print_cipher(cipher, nread);
        }
        else {
            printf("Encryption failed\n");
            break;
        }

        ntotal += nread;
    }

    fclose(file);
    
    printf("\nTotal encrypted %zu, %d parts\n", ntotal, part);
}

void usage(const char *name)
{
    printf("Encrypt string\n");
    printf("Usage\n");
    printf("%s [ -s ] < STRING | FILE_NAME >\n\n", name);
}

int main(int argc, char** argv)
{
    unsigned int *cipher = NULL;;
    char *plain = NULL;
    size_t len;
    int i, ret;
    struct stat path_stat;
    char *path = NULL;
    int isString = 0;
    
    if (argc < 2) {
        usage(argv[0]);
        exit(1);
    }

    if (strncmp(argv[1], "-s", 2) == 0) {
        if (argc < 3) {
            usage(argv[0]);
            exit(1);
        }
        isString = 1;
        path = argv[2];
    }
    else {
        path = argv[1];
    }

    mbedtls_ctr_drbg_init(&ctr_drbg);
    mbedtls_entropy_init(&entropy);

    ret = mbedtls_ctr_drbg_seed(&ctr_drbg, mbedtls_entropy_func, &entropy, (const unsigned char *)pers, strlen(pers));
    if (ret != 0) {
        printf("Failed\nmbedtls_ctr_drbg_seed returned %d\n", ret);
        exit(1);
    }

    mbedtls_ctr_drbg_set_prediction_resistance(&ctr_drbg, MBEDTLS_CTR_DRBG_PR_OFF);

    stat(path, &path_stat);
    if (S_ISREG(path_stat.st_mode) && !isString) {
        /* path is a file */
        encdec_file(path);
    }
    else {
        /* just a string */
        len = strlen(path);

        cipher = malloc(sizeof(unsigned int) * len);
        plain = malloc(len + 1);

        memset(plain, 0, len + 1);
        
        ret = enc(path, len, cipher);
        if (ret == 0) {
            printf("Enc(%zu):\n", len);

            print_cipher(cipher, len);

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
        }
    }

    printf("\n");
    
    if (cipher)
        free(cipher);
    if (plain)
        free(plain);
    
    mbedtls_ctr_drbg_free(&ctr_drbg);
    mbedtls_entropy_free(&entropy);

    return 0;
}

