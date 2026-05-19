#include "data_storage.h"
#include "data_acquisition.h"

#include "core1_ipc.h"

#include "sensor_setup.h"
#include "sst.h"
#include "storage_queue.h"

#include "../ntp/ntp.h"
#include "../util/config.h"
#include "../util/log.h"

#include "ff.h"
#include "pico/multicore.h"
#include "pico/platform.h"
#include "pico/time.h"
#include "pico/unique_id.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static FIL recording;
static bool recording_open = false;
static uint32_t unsynced_bytes = 0;
static uint64_t max_chunk_write_us = 0;
static uint64_t max_sync_us = 0;

#define STORAGE_SYNC_THRESHOLD_BYTES (64u * 1024u)

static void storage_send_event(enum storage_session_event event_id) {
    multicore_fifo_push_blocking(CORE1_FIFO_WORD(CORE1_FIFO_FAMILY_STORAGE_EVENT, event_id));
}

static FRESULT write_exact(const void *buf, UINT n) {
    UINT bw;
    FRESULT fr = f_write(&recording, buf, n, &bw);
    return fr != FR_OK ? fr : (bw == n ? FR_OK : FR_DISK_ERR);
}

static int fail_session(const char *what, FRESULT fr) {
    if (recording_open) {
        f_close(&recording);
        recording_open = false;
    }
    LOG("STORAGE", "%s failed: %d\n", what, fr);
    log_core1_flush();
    return storage_backend_status_from_fresult(fr);
}

int setup_storage(void) {
    static FATFS fs;
    FRESULT fr = f_mount(&fs, "", 1);
    if (fr != FR_OK) {
        LOG("STORAGE", "Failed to mount filesystem: %d\n", fr);
        return PICO_ERROR_GENERIC;
    }
    LOG("STORAGE", "Filesystem mounted\n");

    char board_id_str[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    pico_get_unique_board_id_string(board_id_str, 2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1);
    FIL f;
    uint btw;
    fr = f_open(&f, "BOARDID", FA_OPEN_ALWAYS | FA_WRITE);
    if (fr == FR_OK || fr == FR_EXIST) {
        f_write(&f, board_id_str, 2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES, &btw);
    }
    f_close(&f);

    fr = f_mkdir("uploaded");
    if (!(fr == FR_OK || fr == FR_EXIST)) {
        return PICO_ERROR_GENERIC;
    }

    fr = f_mkdir("trash");
    if (!(fr == FR_OK || fr == FR_EXIST)) {
        return PICO_ERROR_GENERIC;
    }

    return 0;
}

static int open_datafile(void) {
    uint16_t index = 1;
    FIL index_fil;
    FRESULT fr = f_open(&index_fil, "INDEX", FA_OPEN_EXISTING | FA_READ);
    if (fr == FR_OK || fr == FR_EXIST) {
        uint br;
        f_read(&index_fil, &index, 2, &br);
        if (br == 2) {
            index = index + 1;
        }
    }
    f_close(&index_fil);

    fr = f_open(&index_fil, "INDEX", FA_OPEN_ALWAYS | FA_WRITE);
    if (fr == FR_OK) {
        f_lseek(&index_fil, 0);
        uint bw;
        f_write(&index_fil, &index, 2, &bw);
        f_close(&index_fil);
    } else {
        return PICO_ERROR_GENERIC;
    }

    char filename[10];
    sprintf(filename, "%05u.SST", index);
    LOG("STORAGE", "Creating file: %s\n", filename);
    fr = f_open(&recording, filename, FA_CREATE_NEW | FA_WRITE);
    if (fr != FR_OK) {
        LOG("STORAGE", "Failed to open %s: %d\n", filename, fr);
        return storage_backend_status_from_fresult(fr);
    }
    recording_open = true;

    struct sst_header h = {"SST", 4, 0, rtc_timestamp()};
    fr = write_exact(&h, sizeof(h));

#if HAS_IMU
    struct chunk_header ch = {CHUNK_TYPE_RATES, 2 * sizeof(struct samplerate_record)};
#else
    struct chunk_header ch = {CHUNK_TYPE_RATES, 1 * sizeof(struct samplerate_record)};
#endif
    if (fr == FR_OK)
        fr = write_exact(&ch, sizeof(ch));

    struct samplerate_record re = {CHUNK_TYPE_TRAVEL, config.travel_sample_rate};
    if (fr == FR_OK)
        fr = write_exact(&re, sizeof(re));

#if HAS_IMU
    re.type = CHUNK_TYPE_IMU;
    re.rate = config.imu_sample_rate;
    if (fr == FR_OK)
        fr = write_exact(&re, sizeof(re));

    uint8_t imu_meta_count = 0;
    if (imu_frame.available)
        imu_meta_count++;
    if (imu_fork.available)
        imu_meta_count++;
    if (imu_rear.available)
        imu_meta_count++;

    if (fr == FR_OK && imu_meta_count > 0) {
        ch.type = CHUNK_TYPE_IMU_META;
        ch.length = 1 + imu_meta_count * sizeof(struct imu_meta_record);
        if (fr == FR_OK)
            fr = write_exact(&ch, sizeof(ch));
        if (fr == FR_OK)
            fr = write_exact(&imu_meta_count, 1);

        if (fr == FR_OK && imu_frame.available) {
            struct imu_meta_record entry = {0, imu_frame.accel_lsb_per_g, imu_frame.gyro_lsb_per_dps};
            fr = write_exact(&entry, sizeof(entry));
        }
        if (fr == FR_OK && imu_fork.available) {
            struct imu_meta_record entry = {1, imu_fork.accel_lsb_per_g, imu_fork.gyro_lsb_per_dps};
            fr = write_exact(&entry, sizeof(entry));
        }
        if (fr == FR_OK && imu_rear.available) {
            struct imu_meta_record entry = {2, imu_rear.accel_lsb_per_g, imu_rear.gyro_lsb_per_dps};
            fr = write_exact(&entry, sizeof(entry));
        }
    }
#endif

    if (fr == FR_OK)
        fr = f_sync(&recording);

    if (fr != FR_OK) {
        f_close(&recording);
        recording_open = false;
        f_unlink(filename);
        LOG("STORAGE", "Failed to initialize %s: %d\n", filename, fr);
        return storage_backend_status_from_fresult(fr);
    }
    return index;
}

static FRESULT write_chunk_unsynced(uint8_t type, const void *payload, uint16_t bytes) {
    FSIZE_t start = f_tell(&recording);
    struct chunk_header ch = {type, bytes};
    uint64_t start_us = time_us_64();
    FRESULT fr = write_exact(&ch, sizeof(ch));
    if (fr == FR_OK && bytes > 0) {
        fr = write_exact(payload, bytes);
    }
    uint64_t elapsed_us = time_us_64() - start_us;
    if (elapsed_us > max_chunk_write_us) {
        max_chunk_write_us = elapsed_us;
    }
    if (fr != FR_OK) {
        FRESULT rollback_fr = f_lseek(&recording, start);
        if (rollback_fr == FR_OK) {
            rollback_fr = f_truncate(&recording);
        }
        if (rollback_fr == FR_OK) {
            rollback_fr = f_sync(&recording);
        }
        return rollback_fr == FR_OK ? fr : rollback_fr;
    }
    unsynced_bytes += sizeof(ch) + bytes;
    return FR_OK;
}

static FRESULT storage_sync_if_due(bool force) {
    uint64_t start_us;
    uint64_t elapsed_us;
    FRESULT fr;

    if (unsynced_bytes == 0) {
        return FR_OK;
    }
    if (!force && unsynced_bytes < STORAGE_SYNC_THRESHOLD_BYTES) {
        return FR_OK;
    }

    start_us = time_us_64();
    fr = f_sync(&recording);
    elapsed_us = time_us_64() - start_us;
    if (elapsed_us > max_sync_us) {
        max_sync_us = elapsed_us;
    }
    if (fr == FR_OK) {
        unsynced_bytes = 0;
    }
    return fr;
}

static int storage_close_success(void) {
    FRESULT fr = storage_sync_if_due(true);
    if (fr != FR_OK) {
        return fail_session("Sync recording", fr);
    }

    LOG("STORAGE", "max_write_us=%llu max_sync_us=%llu\n", max_chunk_write_us, max_sync_us);

    if (recording_open) {
        fr = f_close(&recording);
        recording_open = false;
        if (fr != FR_OK) {
            LOG("STORAGE", "Close failed: %d\n", fr);
            return storage_backend_status_from_fresult(fr);
        }
    }
    log_core1_flush();
    return 0;
}

static int storage_abort_session(int32_t reason) {
    FRESULT fr;

    storage_queue_drop_pending_submits();
    storage_queue_drop_pending_returns();

    if (unsynced_bytes > 0) {
        fr = f_sync(&recording);
        if (fr != FR_OK) {
            LOG("STORAGE", "Abort sync failed: %d\n", fr);
        } else {
            unsynced_bytes = 0;
        }
    }

    if (recording_open) {
        fr = f_close(&recording);
        recording_open = false;
        if (fr != FR_OK) {
            LOG("STORAGE", "Abort close failed: %d\n", fr);
        }
    }

    log_core1_flush();
    return reason < 0 ? reason : STORAGE_BACKEND_STATUS_ABORTED;
}

static FRESULT storage_write_descriptor(const struct storage_descriptor *descriptor) {
    uint16_t bytes;
    FRESULT fr;

    if (descriptor == NULL) {
        return FR_INT_ERR;
    }

    bytes = (uint16_t)(descriptor->record_count * descriptor->record_size);
    fr = write_chunk_unsynced(descriptor->chunk_type, descriptor->buffer, bytes);
    if (fr != FR_OK) {
        return fr;
    }

    if (!storage_queue_return_buffer(descriptor->buffer_kind, descriptor->buffer)) {
        return FR_INT_ERR;
    }

    if (descriptor->chunk_type == CHUNK_TYPE_MARKER) {
        fr = storage_sync_if_due(true);
    }

    return fr;
}

int storage_session_run(void) {
    int index;
    uint32_t command_word = multicore_fifo_pop_blocking();
    struct storage_descriptor descriptor;
    struct storage_control_request control_request = {0};

    if (!core1_fifo_is_family(command_word, CORE1_FIFO_FAMILY_STORAGE_CMD) ||
        CORE1_FIFO_ID(command_word) != STORAGE_CMD_OPEN) {
        return fail_session("Expected storage open", FR_INT_ERR);
    }

    storage_queue_reset();
    storage_control_reset();
    unsynced_bytes = 0;
    max_chunk_write_us = 0;
    max_sync_us = 0;

    index = open_datafile();
    storage_send_event(STORAGE_EVENT_OPEN_RESULT);
    multicore_fifo_push_blocking((uint32_t)index);
    if (index < 0) {
        return index;
    }

    while (true) {
        bool wrote = false;

        while (storage_queue_pop_submit(&descriptor)) {
            FRESULT fr = storage_write_descriptor(&descriptor);
            if (fr != FR_OK) {
                return fail_session("Write queued chunk", fr);
            }
            wrote = true;
            log_core1_drain();

            if (storage_control_snapshot(&control_request) && control_request.type == STORAGE_CONTROL_ABORT) {
                return storage_abort_session(control_request.reason);
            }
        }

        if (wrote) {
            FRESULT fr = storage_sync_if_due(false);
            if (fr != FR_OK) {
                return fail_session("Sync recording", fr);
            }
        }

        log_core1_drain();

        if (!storage_control_snapshot(&control_request)) {
            return fail_session("Read storage control", FR_INT_ERR);
        }
        if (control_request.type == STORAGE_CONTROL_ABORT) {
            return storage_abort_session(control_request.reason);
        }
        if (control_request.type == STORAGE_CONTROL_FINISH && !storage_queue_has_pending_submit()) {
            return storage_close_success();
        }

        tight_loop_contents();
    }
}
