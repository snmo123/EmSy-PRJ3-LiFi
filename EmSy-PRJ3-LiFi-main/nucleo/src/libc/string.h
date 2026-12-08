/* 최소 string.h (newlib 없는 freestanding 빌드용, 구현은 board.c) */
#ifndef LIFI_MIN_STRING_H
#define LIFI_MIN_STRING_H
#include <stddef.h>
void *memcpy(void *d, const void *s, size_t n);
void *memmove(void *d, const void *s, size_t n);
void *memset(void *d, int v, size_t n);
int memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);
#endif
