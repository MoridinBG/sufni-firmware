#if defined(LOG_TO_FILE) && !defined(NDEBUG)

#include "log.h"

#include "../ntp/ntp.h"
#include "ff.h"

#include "pico/critical_section.h"
#include "pico/platform.h"
#include "pico/time.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define LOG_LINE_MAX             256u
#define LOG_QUEUE_CAPACITY       32u
#define LOG_DRAIN_RECORD_BUDGET  4u
#define LOG_SYNC_THRESHOLD_BYTES (4u * 1024u)

struct log_record {
    uint16_t length;
    char text[LOG_LINE_MAX];
};

static critical_section_t log_lock;
static bool log_lock_initialized = false;

static struct log_record log_queue[LOG_QUEUE_CAPACITY];
static uint16_t log_queue_head = 0;
static uint16_t log_queue_tail = 0;
static uint16_t log_queue_count = 0;
static uint32_t log_dropped_lines = 0;

static FIL log_file;
static bool log_file_open = false;
static bool log_file_requested = false;
static bool log_file_disabled = false;
static bool log_accepting_file_logs = true;
static bool log_close_requested = false;
static bool log_core1_owner_started = false;

static uint32_t log_unsynced_bytes = 0;
static char log_filename[28];

static uint32_t log_core0_filesystem_depth = 0;
static bool log_core1_drain_active = false;

static void log_ensure_lock(void) {
    if (!log_lock_initialized) {
        critical_section_init(&log_lock);
        log_lock_initialized = true;
    }
}

static uint16_t log_ring_next(uint16_t index) { return (uint16_t)((index + 1u) % LOG_QUEUE_CAPACITY); }

static void log_queue_clear_locked(void) {
    log_queue_head = 0;
    log_queue_tail = 0;
    log_queue_count = 0;
    log_dropped_lines = 0;
}

static void log_enqueue_file_line(const char *text, size_t length) {
    if (text == NULL || length == 0) {
        return;
    }

    if (length >= LOG_LINE_MAX) {
        length = LOG_LINE_MAX - 1u;
    }

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    if (log_accepting_file_logs && !log_file_disabled && !log_close_requested) {
        if (log_queue_count < LOG_QUEUE_CAPACITY) {
            struct log_record *record = &log_queue[log_queue_head];
            record->length = (uint16_t)length;
            memcpy(record->text, text, length);
            record->text[length] = '\0';
            log_queue_head = log_ring_next(log_queue_head);
            log_queue_count++;
        } else {
            log_dropped_lines++;
        }
    }
    critical_section_exit(&log_lock);
}

static bool log_dequeue_file_line(char *text, size_t *length) {
    struct log_record record = {0};
    uint32_t dropped_lines = 0;
    bool has_record = false;

    if (text == NULL || length == NULL) {
        return false;
    }

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    if (log_dropped_lines > 0) {
        dropped_lines = log_dropped_lines;
        log_dropped_lines = 0;
    } else if (log_queue_count > 0) {
        record = log_queue[log_queue_tail];
        log_queue_tail = log_ring_next(log_queue_tail);
        log_queue_count--;
        has_record = true;
    }
    critical_section_exit(&log_lock);

    if (dropped_lines > 0) {
        int n = snprintf(text, LOG_LINE_MAX, "[LOG] dropped %lu file log lines\n", (unsigned long)dropped_lines);
        if (n <= 0) {
            return false;
        }
        *length = (size_t)n >= LOG_LINE_MAX ? LOG_LINE_MAX - 1u : (size_t)n;
        return true;
    }

    if (!has_record) {
        return false;
    }

    memcpy(text, record.text, record.length);
    text[record.length] = '\0';
    *length = record.length;
    return true;
}

static bool log_core1_try_begin_drain(void) {
    bool ok = false;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    if (log_core0_filesystem_depth == 0 && !log_core1_drain_active) {
        log_core1_drain_active = true;
        ok = true;
    }
    critical_section_exit(&log_lock);

    return ok;
}

static void log_core1_end_drain(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_core1_drain_active = false;
    critical_section_exit(&log_lock);
}

static bool log_should_open_file(char *filename, size_t filename_size) {
    bool should_open;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    should_open = log_file_requested && !log_file_open && !log_file_disabled;
    if (should_open) {
        snprintf(filename, filename_size, "%s", log_filename);
    }
    critical_section_exit(&log_lock);

    return should_open;
}

static void log_disable_file_logging(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_file_open = false;
    log_file_requested = false;
    log_file_disabled = true;
    log_accepting_file_logs = false;
    log_close_requested = false;
    log_queue_clear_locked();
    critical_section_exit(&log_lock);
}

static FRESULT log_open_file_if_needed(void) {
    char filename[sizeof(log_filename)];

    if (!log_should_open_file(filename, sizeof(filename))) {
        return FR_OK;
    }

    FRESULT fr = f_mkdir("logs");
    if (!(fr == FR_OK || fr == FR_EXIST)) {
        log_disable_file_logging();
        return fr;
    }

    fr = f_open(&log_file, filename, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) {
        log_disable_file_logging();
        return fr;
    }

    log_ensure_lock();
    critical_section_enter_blocking(&log_lock);
    log_file_open = true;
    log_unsynced_bytes = 0;
    critical_section_exit(&log_lock);

    return FR_OK;
}

static bool log_is_close_requested(void) {
    bool close_requested;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    close_requested = log_close_requested;
    critical_section_exit(&log_lock);

    return close_requested;
}

static bool log_is_file_open(void) {
    bool open;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    open = log_file_open;
    critical_section_exit(&log_lock);

    return open;
}

static FRESULT log_write_exact(const char *text, size_t length) {
    UINT bytes_written = 0;

    if (length == 0) {
        return FR_OK;
    }

    FRESULT fr = f_write(&log_file, text, (UINT)length, &bytes_written);
    if (fr != FR_OK) {
        return fr;
    }
    if (bytes_written != length) {
        return FR_DISK_ERR;
    }

    log_unsynced_bytes += (uint32_t)length;
    return FR_OK;
}

static FRESULT log_sync_if_due(bool force) {
    if (log_unsynced_bytes == 0) {
        return FR_OK;
    }
    if (!force && log_unsynced_bytes < LOG_SYNC_THRESHOLD_BYTES) {
        return FR_OK;
    }

    FRESULT fr = f_sync(&log_file);
    if (fr == FR_OK) {
        log_unsynced_bytes = 0;
    }
    return fr;
}

static void log_mark_close_complete(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_file_open = false;
    log_file_requested = false;
    log_file_disabled = true;
    log_accepting_file_logs = false;
    log_close_requested = false;
    log_queue_clear_locked();
    critical_section_exit(&log_lock);
}

static void log_core1_drain_internal(bool force) {
    char line[LOG_LINE_MAX];
    size_t length = 0;
    uint32_t records_left;
    bool close_requested;

    if (!log_core1_try_begin_drain()) {
        return;
    }

    if (log_open_file_if_needed() != FR_OK) {
        log_core1_end_drain();
        return;
    }

    close_requested = log_is_close_requested();
    records_left = (force || close_requested) ? UINT32_MAX : LOG_DRAIN_RECORD_BUDGET;

    while (records_left > 0 && log_is_file_open() && log_dequeue_file_line(line, &length)) {
        FRESULT fr = log_write_exact(line, length);
        if (fr != FR_OK) {
            f_close(&log_file);
            log_disable_file_logging();
            log_core1_end_drain();
            return;
        }
        records_left--;
    }

    if (log_is_file_open()) {
        FRESULT fr = log_sync_if_due(force || close_requested);
        if (fr != FR_OK) {
            f_close(&log_file);
            log_disable_file_logging();
            log_core1_end_drain();
            return;
        }
    }

    if (close_requested) {
        if (log_is_file_open()) {
            f_close(&log_file);
        }
        log_mark_close_complete();
    }

    log_core1_end_drain();
}

void log_pre_core1_flush(void) {
    bool owner_started;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    owner_started = log_core1_owner_started;
    critical_section_exit(&log_lock);

    if (!owner_started) {
        log_core1_drain_internal(true);
    }
}

static void log_pre_core1_flush_and_close(void) {
    log_pre_core1_flush();

    if (log_is_close_requested()) {
        log_disable_file_logging();
    }
}

void log_init(void) {
    time_t now = rtc_timestamp();
    struct tm *t = gmtime(&now);
    struct tm fallback = {0};

    if (t == NULL) {
        t = &fallback;
    }

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    snprintf(log_filename, sizeof(log_filename), "logs/LOG_%02d%02d%02d%02d%02d.TXT", t->tm_year % 100, t->tm_mon + 1,
             t->tm_mday, t->tm_hour, t->tm_min);
    log_file_requested = true;
    log_file_disabled = false;
    log_accepting_file_logs = true;
    log_close_requested = false;
    critical_section_exit(&log_lock);
}

void log_close(void) {
    bool owner_started;

    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_accepting_file_logs = false;
    log_close_requested = true;
    owner_started = log_core1_owner_started;
    critical_section_exit(&log_lock);

    if (!owner_started) {
        log_pre_core1_flush_and_close();
        return;
    }

    while (owner_started && log_is_close_requested()) {
        tight_loop_contents();
        sleep_ms(1);
    }
}

void log_core1_start(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_core1_owner_started = true;
    critical_section_exit(&log_lock);
}

void log_core1_drain(void) { log_core1_drain_internal(false); }

void log_core1_flush(void) { log_core1_drain_internal(true); }

void log_core0_filesystem_enter(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    log_core0_filesystem_depth++;
    critical_section_exit(&log_lock);

    while (true) {
        bool drain_active;

        critical_section_enter_blocking(&log_lock);
        drain_active = log_core1_drain_active;
        critical_section_exit(&log_lock);

        if (!drain_active) {
            break;
        }
        tight_loop_contents();
    }
}

void log_core0_filesystem_exit(void) {
    log_ensure_lock();

    critical_section_enter_blocking(&log_lock);
    if (log_core0_filesystem_depth > 0) {
        log_core0_filesystem_depth--;
    }
    critical_section_exit(&log_lock);
}

void log_write(const char *source, const char *fmt, ...) {
    char buf[LOG_LINE_MAX];
    int n = snprintf(buf, sizeof(buf), "[%s] ", source);

    if (n < 0) {
        return;
    }

    size_t length = (size_t)n >= sizeof(buf) ? sizeof(buf) - 1u : (size_t)n;

    if (length < sizeof(buf) - 1u) {
        va_list args;
        va_start(args, fmt);
        int body = vsnprintf(buf + length, sizeof(buf) - length, fmt, args);
        va_end(args);

        if (body < 0) {
            return;
        }

        if ((size_t)body >= sizeof(buf) - length) {
            length = sizeof(buf) - 1u;
        } else {
            length += (size_t)body;
        }
    }

    buf[length] = '\0';
    printf("%s", buf);
    log_enqueue_file_line(buf, length);
}

#endif // LOG_TO_FILE && !NDEBUG
