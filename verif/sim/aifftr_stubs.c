#include <stdarg.h>
#include <stdint.h>

typedef struct { int quot; int rem; } div_t;

div_t div(int numerator, int denominator) {
    div_t result;
    result.quot = numerator / denominator;
    result.rem = numerator % denominator;
    return result;
}

static unsigned long rand_seed = 1;
int rand(void) {
    rand_seed = (rand_seed * 1103515245 + 12345) & 0x7fffffff;
    return (int)(rand_seed);
}

void srand(unsigned int seed) { rand_seed = seed; }

int vprintf(const char *format, va_list ap) { return 0; }

int vsprintf(char *str, const char *format, va_list ap) {
    char *dst = str;
    const char *src = format;
    while (*src) {
        if (*src == '%') {
            src++;
            if (*src) src++;
            *dst++ = '?';
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
    return dst - str;
}
