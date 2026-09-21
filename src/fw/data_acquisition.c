#include "data_acquisition.h"
#include "data_storage.h"

#include "core1_ipc.h"
#include "core1_worker.h"
#include "display.h"
#include "fw_state.h"
#include "sensor_setup.h"
#include "storage_queue.h"

#include "../ntp/ntp.h"
#include "../sensor/travel/travel_sensor.h"
#include "../util/config.h"
#include "../util/log.h"

#include "hardware/timer.h"
#include "pico/critical_section.h"
#include "pico/multicore.h"
#include "pico/platform.h"
#include "pico/time.h"

#include <stdint.h>
#include <stdio.h>

#if HAS_GPS
// Drain the UART often enough that the RX buffer stays below full without busy-polling.
static const int64_t GPS_RX_DRAIN_INTERVAL_US = -(int64_t)GPS_RX_BUFFER_SIZE * 1000000 / (GPS_BAUD_RATE / 10) / 2;
#endif

enum {
    TRAVEL_BUFFER_POOL_SIZE = 3,
#if HAS_GPS
    GPS_RECORDING_BUFFER_POOL_SIZE = 8,
#endif
#if HAS_IMU
    IMU_RECORDING_BUFFER_POOL_SIZE = 4,
    TEMPERATURE_BUFFER_POOL_SIZE = 2,
#endif
};

static critical_section_t recording_buffer_lock;
static bool recording_buffer_lock_initialized = false;
static volatile bool recording_accepting_samples = false;

static struct travel_record travel_buffers[TRAVEL_BUFFER_POOL_SIZE][BUFFER_SIZE];
static struct travel_record *travel_free_buffers[TRAVEL_BUFFER_POOL_SIZE];
static uint8_t travel_free_count = 0;
static struct travel_record *active_travel_buffer = NULL;
static uint16_t travel_count = 0;
static repeating_timer_t travel_timer;
static volatile bool travel_timer_running = false;
static ssd1306_t *recording_disp = NULL;
static volatile bool recording_backend_failed = false;
static uint32_t travel_starvation_count = 0;

#if HAS_GPS
static struct gps_record gps_buffers[GPS_RECORDING_BUFFER_POOL_SIZE][GPS_BUFFER_SIZE];
static struct gps_record *gps_free_buffers[GPS_RECORDING_BUFFER_POOL_SIZE];
static uint8_t gps_free_count = 0;
static struct gps_record *gps_active_buffer = NULL;
static uint16_t gps_count = 0;
static repeating_timer_t gps_timer;
static volatile bool gps_timer_running = false;
static uint32_t gps_starvation_count = 0;
#endif

#if HAS_IMU
#define MICROSECONDS_PER_SECOND 1000000LL

static struct imu_record imu_buffers[IMU_RECORDING_BUFFER_POOL_SIZE][IMU_BUFFER_SIZE];
static struct imu_record *imu_free_buffers[IMU_RECORDING_BUFFER_POOL_SIZE];
static uint8_t imu_free_count = 0;
static struct imu_record *active_imu_buffer = NULL;
static uint16_t imu_count = 0;
static repeating_timer_t imu_timer;
static volatile bool imu_timer_running = false;
static struct temperature_record temperature_buffers[TEMPERATURE_BUFFER_POOL_SIZE][TEMPERATURE_LOCATION_COUNT];
static struct temperature_record *temperature_free_buffers[TEMPERATURE_BUFFER_POOL_SIZE];
static uint8_t temperature_free_count = 0;
static repeating_timer_t temperature_timer;
static volatile bool temperature_timer_running = false;
static uint32_t imu_starvation_count = 0;
static uint32_t temperature_starvation_count = 0;
#endif

static void recording_reclaim_returned_buffers(void);
static bool recording_wait_for_backend_event(enum core1_dispatch_event expected_event, int32_t *backend_status);

static bool recording_has_travel_source(void) { return fork_sensor.available || shock_sensor.available; }

static void recording_error(ssd1306_t *disp, const char *message) {
    display_message(disp, message);
    while (true) { tight_loop_contents(); }
}

static void recording_handle_storage_failure(int32_t backend_status) {
    if (recording_backend_failed) {
        return;
    }

    recording_accepting_samples = false;
    recording_backend_failed = true;
    if (storage_backend_status_is_fresult(backend_status)) {
        LOG("REC", "Storage backend failed: FatFS %ld\n", (long)storage_backend_status_to_fresult(backend_status));
    } else {
        LOG("REC", "Storage backend failed: %ld\n", (long)backend_status);
    }

#if HAS_GPS
    if (gps.available && !skip_gps_recording) {
        gps_sensor_power_off(&gps);
        LOG("REC", "GPS powered off\n");
    }
#endif

    state = IDLE;
    if (recording_disp != NULL) {
        display_message(recording_disp, "FILE ERR");
    }
}

static void recording_increment_starvation_count(const char *source) {
    switch (source != NULL ? source[0] : '\0') {
        case 'T':
            travel_starvation_count++;
            break;
#if HAS_GPS
        case 'G':
            gps_starvation_count++;
            break;
#endif
#if HAS_IMU
        case 'I':
            imu_starvation_count++;
            break;
        case 'P':
            temperature_starvation_count++;
            break;
#endif
        default:
            break;
    }
}

static void recording_abort_buffer_starvation(const char *source) {
    int32_t backend_status = 0;

    if (recording_backend_failed) {
        return;
    }

    recording_accepting_samples = false;
    recording_backend_failed = true;
    recording_increment_starvation_count(source);

    if (travel_timer_running) {
        cancel_repeating_timer(&travel_timer);
        travel_timer_running = false;
    }
#if HAS_GPS
    if (gps_timer_running) {
        cancel_repeating_timer(&gps_timer);
        gps_timer_running = false;
    }
    if (gps.available && !skip_gps_recording) {
        gps_sensor_power_off(&gps);
        LOG("REC", "GPS powered off\n");
    }
#endif
#if HAS_IMU
    if (temperature_timer_running) {
        cancel_repeating_timer(&temperature_timer);
        temperature_timer_running = false;
    }
    if (imu_timer_running) {
        cancel_repeating_timer(&imu_timer);
        imu_timer_running = false;
    }
#endif

    LOG("REC", "Buffer starvation: %s\n", source != NULL ? source : "?");
    storage_control_publish(STORAGE_CONTROL_ABORT, STORAGE_BACKEND_STATUS_BUFFER_STARVED);
    if (!recording_wait_for_backend_event(CORE1_DISPATCH_EVENT_BACKEND_ERROR, &backend_status)) {
        LOG("REC", "Storage abort did not return expected backend error event\n");
    } else {
        LOG("REC", "Storage abort completed: %ld\n", (long)backend_status);
    }

    state = IDLE;
    if (recording_disp != NULL) {
        display_message(recording_disp, "BUF ERR");
    }
}

static void recording_abort_stop_buffer_starvation(const char *source) {
    int32_t backend_status = 0;

    if (recording_backend_failed) {
        return;
    }

    recording_backend_failed = true;
    recording_increment_starvation_count(source);
    LOG("REC", "Final buffer submit failed: %s\n", source != NULL ? source : "?");
    storage_control_publish(STORAGE_CONTROL_ABORT, STORAGE_BACKEND_STATUS_BUFFER_STARVED);

    if (!recording_wait_for_backend_event(CORE1_DISPATCH_EVENT_BACKEND_ERROR, &backend_status)) {
        LOG("REC", "Storage abort did not return expected backend error event\n");
    } else {
        LOG("REC", "Storage abort completed: %ld\n", (long)backend_status);
    }

    state = IDLE;
    if (recording_disp != NULL) {
        display_message(recording_disp, "BUF ERR");
    }
}

static void storage_push_command(enum storage_session_command command) {
    multicore_fifo_push_blocking(CORE1_FIFO_WORD(CORE1_FIFO_FAMILY_STORAGE_CMD, command));
}

static bool storage_expect_event(enum storage_session_event expected_event) {
    uint32_t event_word = multicore_fifo_pop_blocking();

    if (core1_fifo_is_family(event_word, CORE1_FIFO_FAMILY_STORAGE_EVENT)) {
        if (CORE1_FIFO_ID(event_word) == (uint32_t)expected_event) {
            return true;
        }

        recording_handle_storage_failure(PICO_ERROR_GENERIC);
        return false;
    }

    if (core1_fifo_is_family(event_word, CORE1_FIFO_FAMILY_DISPATCH_EVENT)) {
        int32_t backend_status = (int32_t)multicore_fifo_pop_blocking();
        recording_handle_storage_failure(backend_status);
        return false;
    }

    recording_handle_storage_failure(PICO_ERROR_GENERIC);
    return false;
}

static void recording_ensure_buffer_lock(void) {
    if (!recording_buffer_lock_initialized) {
        critical_section_init(&recording_buffer_lock);
        recording_buffer_lock_initialized = true;
    }
}

static void recording_return_buffer_locked(enum storage_buffer_kind kind, void *buffer) {
    if (buffer == NULL) {
        return;
    }

    switch (kind) {
        case STORAGE_BUFFER_TRAVEL:
            if (travel_free_count < TRAVEL_BUFFER_POOL_SIZE) {
                travel_free_buffers[travel_free_count++] = (struct travel_record *)buffer;
            }
            break;
#if HAS_GPS
        case STORAGE_BUFFER_GPS:
            if (gps_free_count < GPS_RECORDING_BUFFER_POOL_SIZE) {
                gps_free_buffers[gps_free_count++] = (struct gps_record *)buffer;
            }
            break;
#endif
#if HAS_IMU
        case STORAGE_BUFFER_IMU:
            if (imu_free_count < IMU_RECORDING_BUFFER_POOL_SIZE) {
                imu_free_buffers[imu_free_count++] = (struct imu_record *)buffer;
            }
            break;
        case STORAGE_BUFFER_TEMPERATURE:
            if (temperature_free_count < TEMPERATURE_BUFFER_POOL_SIZE) {
                temperature_free_buffers[temperature_free_count++] = (struct temperature_record *)buffer;
            }
            break;
#endif
        default:
            break;
    }
}

static void recording_reclaim_returned_buffers(void) {
    struct storage_buffer_return returned;

    recording_ensure_buffer_lock();

    while (storage_queue_pop_return(&returned)) {
        critical_section_enter_blocking(&recording_buffer_lock);
        recording_return_buffer_locked(returned.buffer_kind, returned.buffer);
        critical_section_exit(&recording_buffer_lock);
    }
}

static bool recording_wait_for_backend_event(enum core1_dispatch_event expected_event, int32_t *backend_status) {
    while (!multicore_fifo_rvalid()) {
        recording_reclaim_returned_buffers();
        tight_loop_contents();
    }

    return core1_wait_for_event(expected_event, backend_status);
}

static bool recording_submit_buffer(enum storage_buffer_kind kind, uint8_t chunk_type, void *buffer,
                                    uint16_t record_count, uint16_t record_size) {
    if (recording_backend_failed || record_count == 0) {
        return true;
    }

    struct storage_descriptor descriptor = {
        .chunk_type = chunk_type,
        .buffer_kind = kind,
        .buffer = buffer,
        .record_count = record_count,
        .record_size = record_size,
    };
    return storage_queue_submit(&descriptor);
}

static bool recording_submit_marker(void) {
    struct storage_descriptor descriptor = {
        .chunk_type = CHUNK_TYPE_MARKER,
        .buffer_kind = STORAGE_BUFFER_NONE,
        .buffer = NULL,
        .record_count = 0,
        .record_size = 0,
    };
    return storage_queue_submit(&descriptor);
}

static bool recording_take_free_travel_buffer_locked(void) {
    if (travel_free_count == 0) {
        return false;
    }
    active_travel_buffer = travel_free_buffers[--travel_free_count];
    travel_count = 0;
    return true;
}

static bool recording_detach_travel_buffer_locked(struct travel_record **buffer, uint16_t *count) {
    if (buffer == NULL || count == NULL || active_travel_buffer == NULL) {
        return false;
    }

    *buffer = active_travel_buffer;
    *count = travel_count;
    active_travel_buffer = NULL;
    travel_count = 0;
    return recording_take_free_travel_buffer_locked();
}

static bool recording_detach_travel_buffer(struct travel_record **buffer, uint16_t *count) {
    bool ok;

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    ok = recording_detach_travel_buffer_locked(buffer, count);
    critical_section_exit(&recording_buffer_lock);

    return ok;
}

static bool recording_detach_final_travel_buffer(struct travel_record **buffer, uint16_t *count) {
    bool ok = false;

    if (buffer == NULL || count == NULL) {
        return false;
    }

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    if (active_travel_buffer != NULL && travel_count > 0) {
        *buffer = active_travel_buffer;
        *count = travel_count;
        active_travel_buffer = NULL;
        travel_count = 0;
        ok = true;
    } else {
        *buffer = NULL;
        *count = 0;
        ok = true;
    }
    critical_section_exit(&recording_buffer_lock);

    return ok;
}

#if HAS_IMU
static bool recording_detach_imu_buffer_locked(struct imu_record **buffer, uint16_t *count);
#endif

static bool recording_detach_marker_buffers(struct travel_record **travel_buffer, uint16_t *travel_size
#if HAS_IMU
                                            ,
                                            struct imu_record **imu_buffer, uint16_t *imu_size
#endif
) {
    bool ok = true;

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);

    if (travel_buffer != NULL && travel_size != NULL) {
        *travel_buffer = NULL;
        *travel_size = 0;
        if (travel_count > 0) {
            ok = recording_detach_travel_buffer_locked(travel_buffer, travel_size);
        }
    }

#if HAS_IMU
    if (ok && imu_buffer != NULL && imu_size != NULL) {
        *imu_buffer = NULL;
        *imu_size = 0;
        if (imu_count > 0) {
            ok = recording_detach_imu_buffer_locked(imu_buffer, imu_size);
        }
    }
#endif

    critical_section_exit(&recording_buffer_lock);
    return ok;
}

#if HAS_GPS
static bool recording_take_free_gps_buffer_locked(void) {
    if (gps_free_count == 0) {
        return false;
    }
    gps_active_buffer = gps_free_buffers[--gps_free_count];
    gps_count = 0;
    return true;
}

static bool recording_detach_gps_buffer(struct gps_record **buffer, uint16_t *count) {
    bool ok = false;

    if (buffer == NULL || count == NULL) {
        return false;
    }

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    if (gps_active_buffer != NULL) {
        *buffer = gps_active_buffer;
        *count = gps_count;
        gps_active_buffer = NULL;
        gps_count = 0;
        ok = recording_take_free_gps_buffer_locked();
    }
    critical_section_exit(&recording_buffer_lock);

    return ok;
}

static bool recording_detach_final_gps_buffer(struct gps_record **buffer, uint16_t *count) {
    bool ok = false;

    if (buffer == NULL || count == NULL) {
        return false;
    }

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    if (gps_active_buffer != NULL && gps_count > 0) {
        *buffer = gps_active_buffer;
        *count = gps_count;
        gps_active_buffer = NULL;
        gps_count = 0;
        ok = true;
    } else {
        *buffer = NULL;
        *count = 0;
        ok = true;
    }
    critical_section_exit(&recording_buffer_lock);

    return ok;
}
#endif

#if HAS_IMU
static bool recording_take_free_imu_buffer_locked(void) {
    if (imu_free_count == 0) {
        return false;
    }
    active_imu_buffer = imu_free_buffers[--imu_free_count];
    imu_count = 0;
    return true;
}

static bool recording_detach_imu_buffer_locked(struct imu_record **buffer, uint16_t *count) {
    if (buffer == NULL || count == NULL || active_imu_buffer == NULL) {
        return false;
    }

    *buffer = active_imu_buffer;
    *count = imu_count;
    active_imu_buffer = NULL;
    imu_count = 0;
    return recording_take_free_imu_buffer_locked();
}

static bool recording_detach_imu_buffer(struct imu_record **buffer, uint16_t *count) {
    bool ok;

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    ok = recording_detach_imu_buffer_locked(buffer, count);
    critical_section_exit(&recording_buffer_lock);

    return ok;
}

static bool recording_detach_final_imu_buffer(struct imu_record **buffer, uint16_t *count) {
    bool ok = false;

    if (buffer == NULL || count == NULL) {
        return false;
    }

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    if (active_imu_buffer != NULL && imu_count > 0) {
        *buffer = active_imu_buffer;
        *count = imu_count;
        active_imu_buffer = NULL;
        imu_count = 0;
        ok = true;
    } else {
        *buffer = NULL;
        *count = 0;
        ok = true;
    }
    critical_section_exit(&recording_buffer_lock);

    return ok;
}

static struct temperature_record *recording_take_free_temperature_buffer(void) {
    struct temperature_record *buffer = NULL;

    recording_ensure_buffer_lock();
    critical_section_enter_blocking(&recording_buffer_lock);
    if (temperature_free_count > 0) {
        buffer = temperature_free_buffers[--temperature_free_count];
    }
    critical_section_exit(&recording_buffer_lock);

    return buffer;
}
#endif

#if HAS_GPS
void recording_on_gps_fix(const struct gps_telemetry *telemetry) {
    bool needs_flush;
    struct gps_record *buffer_to_submit = NULL;
    uint16_t submit_count = 0;
    struct gps_record record;

    gps_last_satellites = telemetry->satellites;
    gps_last_epe = telemetry->epe_3d;

    if (!recording_accepting_samples || state != RECORD) {
        return;
    }

    recording_reclaim_returned_buffers();

    critical_section_enter_blocking(&recording_buffer_lock);
    needs_flush = gps_count == GPS_BUFFER_SIZE;
    critical_section_exit(&recording_buffer_lock);

    if (needs_flush) {
        if (!recording_detach_gps_buffer(&buffer_to_submit, &submit_count) ||
            !recording_submit_buffer(STORAGE_BUFFER_GPS, CHUNK_TYPE_GPS, buffer_to_submit, submit_count,
                                     sizeof(*buffer_to_submit))) {
            recording_abort_buffer_starvation("GPS");
            return;
        }
    }

    record = (struct gps_record){
        .date = telemetry->date,
        .time_ms = telemetry->time_ms,
        .latitude = telemetry->latitude,
        .longitude = telemetry->longitude,
        .altitude = telemetry->altitude,
        .speed = telemetry->speed,
        .heading = telemetry->heading,
        .fix_mode = (uint8_t)telemetry->fix_mode,
        .satellites = telemetry->satellites,
        .epe_2d = telemetry->epe_2d,
        .epe_3d = telemetry->epe_3d,
    };

    critical_section_enter_blocking(&recording_buffer_lock);
    if (gps_active_buffer == NULL || gps_count >= GPS_BUFFER_SIZE) {
        critical_section_exit(&recording_buffer_lock);
        recording_abort_buffer_starvation("GPS");
        return;
    }
    gps_active_buffer[gps_count++] = record;
    critical_section_exit(&recording_buffer_lock);
}

static bool gps_timer_cb(repeating_timer_t *rt) {
    if (gps.available) {
        gps.process(&gps);
    }
    // Keep draining GPS bytes while waiting for a fix so GPS_WAIT sees fresh fix status and telemetry.
    if (state == RECORD && !recording_accepting_samples) {
        gps_timer_running = false;
        return false;
    }
    return state == RECORD || state == GPS_WAIT;
}

void recording_start_gps_timer(ssd1306_t *disp) {
    if (!add_repeating_timer_us(GPS_RX_DRAIN_INTERVAL_US, gps_timer_cb, NULL, &gps_timer)) {
        recording_error(disp, "GPS TMR ERR");
    }
    gps_timer_running = true;
}

void recording_stop_gps_timer(void) {
    cancel_repeating_timer(&gps_timer);
    gps_timer_running = false;
}
#endif

#if HAS_IMU
static bool imu_temperature_supported(const struct imu_sensor *imu) {
    return imu->temperature_celsius != NULL || (imu->read_temperature != NULL && imu->temp_scale > 0.0f);
}

static bool imu_has_temperature(const struct imu_sensor *imu) {
    return imu->available && imu_temperature_supported(imu);
}

static uint16_t append_temperature_record(struct temperature_record *records, uint16_t count, uint8_t location_id,
                                          struct imu_sensor *imu, int64_t timestamp_utc) {
    if (!imu_has_temperature(imu)) {
        return count;
    }

    records[count].timestamp_utc = timestamp_utc;
    records[count].location_id = location_id;
    records[count].temperature_celsius = imu_sensor_get_temperature_celsius(imu);
    return count + 1;
}

static uint16_t collect_temperature_records(struct temperature_record *records) {
    uint16_t count = 0;
    int64_t timestamp_utc = (int64_t)rtc_timestamp();

    count = append_temperature_record(records, count, TEMPERATURE_LOCATION_FRAME, &imu_frame, timestamp_utc);
    count = append_temperature_record(records, count, TEMPERATURE_LOCATION_FORK, &imu_fork, timestamp_utc);
    count = append_temperature_record(records, count, TEMPERATURE_LOCATION_REAR, &imu_rear, timestamp_utc);

    return count;
}

static bool recording_has_temperature_source(void) {
    return imu_has_temperature(&imu_frame) || imu_has_temperature(&imu_fork) || imu_has_temperature(&imu_rear);
}

static bool recording_capture_temperature(void) {
    struct temperature_record *buffer;
    uint16_t count;

    if (!recording_accepting_samples || state != RECORD) {
        return false;
    }

    recording_reclaim_returned_buffers();
    buffer = recording_take_free_temperature_buffer();
    if (buffer == NULL) {
        recording_abort_buffer_starvation("P-TEMP");
        return false;
    }

    count = collect_temperature_records(buffer);
    if (count == 0) {
        critical_section_enter_blocking(&recording_buffer_lock);
        recording_return_buffer_locked(STORAGE_BUFFER_TEMPERATURE, buffer);
        critical_section_exit(&recording_buffer_lock);
        return true;
    }
    if (!recording_submit_buffer(STORAGE_BUFFER_TEMPERATURE, CHUNK_TYPE_TEMPERATURE, buffer, count, sizeof(*buffer))) {
        recording_abort_buffer_starvation("P-TEMP");
        return false;
    }
    return true;
}

static bool temperature_timer_cb(repeating_timer_t *rt) {
    (void)rt;

    if (state != RECORD) {
        temperature_timer_running = false;
        return false;
    }

    if (!recording_capture_temperature()) {
        temperature_timer_running = false;
        return false;
    }

    return true;
}

static bool imu_cb(repeating_timer_t *rt) {
    uint8_t active_count = 0;
    struct imu_record detached_buffer_records[3];
    struct imu_record *buffer_to_submit = NULL;
    uint16_t submit_count = 0;
    bool needs_flush;
    uint8_t sample_count = 0;

    (void)rt;

    if (!recording_accepting_samples || state != RECORD) {
        return false;
    }

    recording_reclaim_returned_buffers();

    if (imu_frame.available)
        active_count++;
    if (imu_fork.available)
        active_count++;
    if (imu_rear.available)
        active_count++;

    critical_section_enter_blocking(&recording_buffer_lock);
    needs_flush = imu_count + active_count > IMU_BUFFER_SIZE;
    critical_section_exit(&recording_buffer_lock);

    if (needs_flush) {
        if (!recording_detach_imu_buffer(&buffer_to_submit, &submit_count) ||
            !recording_submit_buffer(STORAGE_BUFFER_IMU, CHUNK_TYPE_IMU, buffer_to_submit, submit_count,
                                     sizeof(*buffer_to_submit))) {
            recording_abort_buffer_starvation("IMU");
            return false;
        }
    }

    int16_t ax, ay, az, gx, gy, gz;
    if (imu_frame.available) {
        imu_sensor_read(&imu_frame, &ax, &ay, &az, &gx, &gy, &gz);
        detached_buffer_records[sample_count++] = (struct imu_record){ax, ay, az, gx, gy, gz};
    }
    if (imu_fork.available) {
        imu_sensor_read(&imu_fork, &ax, &ay, &az, &gx, &gy, &gz);
        detached_buffer_records[sample_count++] = (struct imu_record){ax, ay, az, gx, gy, gz};
    }
    if (imu_rear.available) {
        imu_sensor_read(&imu_rear, &ax, &ay, &az, &gx, &gy, &gz);
        detached_buffer_records[sample_count++] = (struct imu_record){ax, ay, az, gx, gy, gz};
    }

    critical_section_enter_blocking(&recording_buffer_lock);
    if (active_imu_buffer == NULL || imu_count + sample_count > IMU_BUFFER_SIZE) {
        critical_section_exit(&recording_buffer_lock);
        recording_abort_buffer_starvation("IMU");
        return false;
    }
    for (uint8_t i = 0; i < sample_count; i++) { active_imu_buffer[imu_count++] = detached_buffer_records[i]; }
    critical_section_exit(&recording_buffer_lock);

    return state == RECORD;
}
#endif

static bool travel_cb(repeating_timer_t *rt) {
    bool needs_flush;
    struct travel_record *buffer_to_submit = NULL;
    uint16_t submit_count = 0;
    uint16_t fork_angle;
    uint16_t shock_angle;

    (void)rt;

    if (!recording_accepting_samples || state != RECORD) {
        travel_timer_running = false;
        return false;
    }

    recording_reclaim_returned_buffers();

    critical_section_enter_blocking(&recording_buffer_lock);
    needs_flush = travel_count == BUFFER_SIZE;
    critical_section_exit(&recording_buffer_lock);

    if (needs_flush) {
        if (!recording_detach_travel_buffer(&buffer_to_submit, &submit_count) ||
            !recording_submit_buffer(STORAGE_BUFFER_TRAVEL, CHUNK_TYPE_TRAVEL, buffer_to_submit, submit_count,
                                     sizeof(*buffer_to_submit))) {
            recording_abort_buffer_starvation("TRAVEL");
            return false;
        }
    }

    fork_angle = fork_sensor.measure(&fork_sensor);
    shock_angle = shock_sensor.measure(&shock_sensor);

    critical_section_enter_blocking(&recording_buffer_lock);
    if (active_travel_buffer == NULL || travel_count >= BUFFER_SIZE) {
        critical_section_exit(&recording_buffer_lock);
        recording_abort_buffer_starvation("TRAVEL");
        return false;
    }
    active_travel_buffer[travel_count].fork_angle = fork_angle;
    active_travel_buffer[travel_count].shock_angle = shock_angle;
    travel_count += 1;
    critical_section_exit(&recording_buffer_lock);

    if (marker_pending) {
        struct travel_record *marker_travel_buffer = NULL;
        uint16_t marker_travel_count = 0;
#if HAS_IMU
        struct imu_record *marker_imu_buffer = NULL;
        uint16_t marker_imu_count = 0;
#endif

        // Flush in-flight Travel/IMU before emitting MARKER
        // so it ends up between complete data batches in the SST stream.
        if (!recording_detach_marker_buffers(&marker_travel_buffer, &marker_travel_count
#if HAS_IMU
                                             ,
                                             &marker_imu_buffer, &marker_imu_count
#endif
                                             )) {
            recording_abort_buffer_starvation("TRAVEL");
            return false;
        }
        if (!recording_submit_buffer(STORAGE_BUFFER_TRAVEL, CHUNK_TYPE_TRAVEL, marker_travel_buffer,
                                     marker_travel_count, sizeof(*marker_travel_buffer))) {
            recording_abort_buffer_starvation("TRAVEL");
            return false;
        }
#if HAS_IMU
        if (!recording_submit_buffer(STORAGE_BUFFER_IMU, CHUNK_TYPE_IMU, marker_imu_buffer, marker_imu_count,
                                     sizeof(*marker_imu_buffer))) {
            recording_abort_buffer_starvation("IMU");
            return false;
        }
#endif
        if (!recording_submit_marker()) {
            recording_abort_buffer_starvation("TRAVEL");
            return false;
        }
        marker_pending = false;
    }

    return state == RECORD;
}

void recording_reset_buffers(void) {
    recording_ensure_buffer_lock();

    critical_section_enter_blocking(&recording_buffer_lock);
    travel_free_count = 0;
    active_travel_buffer = travel_buffers[0];
    travel_count = 0;
    for (uint8_t i = 1; i < TRAVEL_BUFFER_POOL_SIZE; i++) {
        travel_free_buffers[travel_free_count++] = travel_buffers[i];
    }

#if HAS_GPS
    gps_free_count = 0;
    gps_active_buffer = gps_buffers[0];
    gps_count = 0;
    for (uint8_t i = 1; i < GPS_RECORDING_BUFFER_POOL_SIZE; i++) {
        gps_free_buffers[gps_free_count++] = gps_buffers[i];
    }
    gps_timer_running = false;
    gps_starvation_count = 0;
#endif

#if HAS_IMU
    imu_free_count = 0;
    active_imu_buffer = imu_buffers[0];
    imu_count = 0;
    for (uint8_t i = 1; i < IMU_RECORDING_BUFFER_POOL_SIZE; i++) {
        imu_free_buffers[imu_free_count++] = imu_buffers[i];
    }
    temperature_free_count = 0;
    for (uint8_t i = 0; i < TEMPERATURE_BUFFER_POOL_SIZE; i++) {
        temperature_free_buffers[temperature_free_count++] = temperature_buffers[i];
    }
    imu_timer_running = false;
    temperature_timer_running = false;
    imu_starvation_count = 0;
    temperature_starvation_count = 0;
#endif

    travel_timer_running = false;
    travel_starvation_count = 0;
    marker_pending = false;
    recording_accepting_samples = false;
    critical_section_exit(&recording_buffer_lock);
}

// OPEN reserves the next SST file on core 1; sample buffers are owned by local static pools.
void recording_start(ssd1306_t *disp) {
    int32_t backend_status = 0;
    char msg[16];
    bool travel_active;

    recording_accepting_samples = false;
    recording_backend_failed = false;
    recording_disp = disp;
    sprintf(msg, "REC:%s|%s", fork_sensor.available ? "F" : ".", shock_sensor.available ? "S" : ".");
    display_message(disp, msg);

    if (!core1_request_mode(CORE1_MODE_STORAGE)) {
        recording_error(disp, "STO BUSY");
    }

    if (!core1_wait_for_event(CORE1_DISPATCH_EVENT_STORAGE_READY, &backend_status)) {
        recording_error(disp, "STO IPC ERR");
    }

    storage_push_command(STORAGE_CMD_OPEN);
    if (!storage_expect_event(STORAGE_EVENT_OPEN_RESULT)) {
        recording_disp = NULL;
        return;
    }
    int index = (int)multicore_fifo_pop_blocking();
    if (index < 0) {
        if (storage_backend_status_is_fresult(index)) {
            LOG("REC", "Failed to open data file: FatFS %ld\n", (long)storage_backend_status_to_fresult(index));
        } else {
            LOG("REC", "Failed to open data file: %d\n", index);
        }
        recording_error(disp, "FILE ERR");
    }

    LOG("REC", "Recording to file index %d\n", index);

#if HAS_IMU
    bool temperature_active = recording_has_temperature_source();
#endif

    recording_accepting_samples = true;

    travel_active = recording_has_travel_source();
    if (travel_active &&
        !add_repeating_timer_us(-1000000 / config.travel_sample_rate, travel_cb, NULL, &travel_timer)) {
        recording_error(disp, "TEL TMR ERR");
    }
    if (!travel_active) {
        LOG("REC", "No travel sensors available; travel sampling disabled\n");
    }
    travel_timer_running = travel_active;

#if HAS_IMU
    bool imu_active = imu_frame.available || imu_fork.available || imu_rear.available;
    if (imu_active && !add_repeating_timer_us(-1000000 / config.imu_sample_rate, imu_cb, NULL, &imu_timer)) {
        recording_error(disp, "IMU TMR ERR");
    }
    imu_timer_running = imu_active;
    if (temperature_active &&
        !add_repeating_timer_us(-((int64_t)config.temperature_period_seconds * MICROSECONDS_PER_SECOND),
                                temperature_timer_cb, NULL, &temperature_timer)) {
        recording_error(disp, "TEMP TMR ERR");
    }
    temperature_timer_running = temperature_active;
#endif

#if HAS_GPS
    if (gps.available && !skip_gps_recording &&
        !add_repeating_timer_us(GPS_RX_DRAIN_INTERVAL_US, gps_timer_cb, NULL, &gps_timer)) {
        recording_error(disp, "GPS TMR ERR");
    }
    gps_timer_running = gps.available && !skip_gps_recording;
#endif
}

void recording_stop(void) {
    int32_t backend_status = 0;
    bool travel_active = travel_timer_running || recording_has_travel_source();
    struct travel_record *final_travel_buffer = NULL;
    uint16_t final_travel_count = 0;
#if HAS_GPS
    struct gps_record *final_gps_buffer = NULL;
    uint16_t final_gps_count = 0;
#endif
#if HAS_IMU
    struct imu_record *final_imu_buffer = NULL;
    uint16_t final_imu_count = 0;
#endif

    recording_accepting_samples = false;

#if HAS_IMU
    if (temperature_timer_running) {
        cancel_repeating_timer(&temperature_timer);
        temperature_timer_running = false;
    }
#endif

    if (travel_timer_running) {
        cancel_repeating_timer(&travel_timer);
        travel_timer_running = false;
    }

#if HAS_GPS
    if (gps_timer_running) {
        cancel_repeating_timer(&gps_timer);
        gps_timer_running = false;
    }
    if (gps.available && !skip_gps_recording) {
        gps_sensor_power_off(&gps);
        LOG("REC", "GPS powered off\n");
    }
#endif

#if HAS_IMU
    bool imu_active = imu_frame.available || imu_fork.available || imu_rear.available;
    if (imu_active) {
        cancel_repeating_timer(&imu_timer);
        imu_timer_running = false;
    }
#endif

    if (recording_backend_failed) {
        recording_disp = NULL;
        return;
    }

    recording_reclaim_returned_buffers();

    if (travel_active && (!recording_detach_final_travel_buffer(&final_travel_buffer, &final_travel_count) ||
                          !recording_submit_buffer(STORAGE_BUFFER_TRAVEL, CHUNK_TYPE_TRAVEL, final_travel_buffer,
                                                   final_travel_count, sizeof(*final_travel_buffer)))) {
        recording_abort_stop_buffer_starvation("TRAVEL");
        recording_disp = NULL;
        return;
    }

#if HAS_GPS
    if (!recording_detach_final_gps_buffer(&final_gps_buffer, &final_gps_count) ||
        !recording_submit_buffer(STORAGE_BUFFER_GPS, CHUNK_TYPE_GPS, final_gps_buffer, final_gps_count,
                                 sizeof(*final_gps_buffer))) {
        recording_abort_stop_buffer_starvation("GPS");
        recording_disp = NULL;
        return;
    }
#endif

#if HAS_IMU
    if (imu_active && (!recording_detach_final_imu_buffer(&final_imu_buffer, &final_imu_count) ||
                       !recording_submit_buffer(STORAGE_BUFFER_IMU, CHUNK_TYPE_IMU, final_imu_buffer, final_imu_count,
                                                sizeof(*final_imu_buffer)))) {
        recording_abort_stop_buffer_starvation("IMU");
        recording_disp = NULL;
        return;
    }
#endif

    storage_control_publish(STORAGE_CONTROL_FINISH, 0);

    if (!recording_wait_for_backend_event(CORE1_DISPATCH_EVENT_BACKEND_COMPLETE, &backend_status) ||
        backend_status < 0) {
        recording_error(recording_disp, "FILE ERR");
    }

    LOG("REC", "queue submit_hw=%u return_hw=%u starve T/G/I/P=%lu/%lu/%lu/%lu\n",
        (unsigned)storage_queue_submit_high_water(), (unsigned)storage_queue_return_high_water(),
        (unsigned long)travel_starvation_count,
#if HAS_GPS
        (unsigned long)gps_starvation_count,
#else
        0ul,
#endif
#if HAS_IMU
        (unsigned long)imu_starvation_count, (unsigned long)temperature_starvation_count
#else
        0ul, 0ul
#endif
    );
#if HAS_GPS
    if (gps.available && !skip_gps_recording) {
        LOG("GPS", "rx_overflow=%lu\n", (unsigned long)gps_sensor_rx_overflow_count(&gps));
    }
#endif

    recording_disp = NULL;
}
