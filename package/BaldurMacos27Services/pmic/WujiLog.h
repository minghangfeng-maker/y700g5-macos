// SPDX-License-Identifier: BSD-2-Clause-Patent
// WUJI_LOG(format, ...): IOLog with the format kept in __DATA_CONST, as BootLog.c keeps its formats: the kernel's __TEXT (header,
// constants, strings) has to fit a hole of the original __PRELINK_TEXT, and the battery service's messages did not fit (apfs-90 build).
#ifndef WUJI_LOG_H
#define WUJI_LOG_H
#include <stdarg.h>
#include <IOKit/IOLib.h>
static inline void wuji_log(const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    IOLogv(format, ap);
    va_end(ap);
}
#define WUJI_LOG(format, ...) do { \
    static const char wuji_log_format[] __attribute__((section("__DATA_CONST,__const"))) = format; \
    wuji_log(wuji_log_format, ##__VA_ARGS__); \
} while (0)
#endif
