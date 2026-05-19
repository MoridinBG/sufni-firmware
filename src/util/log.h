#ifndef _LOG_H
#define _LOG_H

#include <stdio.h>

#ifdef NDEBUG
#define LOG(source, fmt, ...)
#define log_init()
#define log_close()
#define log_core1_start()
#define log_core1_drain()
#define log_core1_flush()
#define log_pre_core1_flush()
#define log_core0_filesystem_enter()
#define log_core0_filesystem_exit()
#else

#ifdef LOG_TO_FILE
void log_write(const char *source, const char *fmt, ...);
void log_init(void);
void log_close(void);
void log_core1_start(void);
void log_core1_drain(void);
void log_core1_flush(void);
void log_pre_core1_flush(void);
void log_core0_filesystem_enter(void);
void log_core0_filesystem_exit(void);
#define LOG(source, fmt, ...) log_write(source, fmt, ##__VA_ARGS__)
#else
#define LOG(source, fmt, ...) printf("[" source "] " fmt, ##__VA_ARGS__)
#define log_init()
#define log_close()
#define log_core1_start()
#define log_core1_drain()
#define log_core1_flush()
#define log_pre_core1_flush()
#define log_core0_filesystem_enter()
#define log_core0_filesystem_exit()
#endif

#endif // NDEBUG

#endif // _LOG_H
