#ifndef STORAGE_QUEUE_H
#define STORAGE_QUEUE_H

#include <stdbool.h>
#include <stdint.h>

enum storage_buffer_kind {
    STORAGE_BUFFER_NONE = 0,
    STORAGE_BUFFER_TRAVEL,
    STORAGE_BUFFER_GPS,
    STORAGE_BUFFER_IMU,
    STORAGE_BUFFER_TEMPERATURE,
};

struct storage_descriptor {
    uint8_t chunk_type;
    enum storage_buffer_kind buffer_kind;
    void *buffer;
    uint16_t record_count;
    uint16_t record_size;
};

struct storage_buffer_return {
    enum storage_buffer_kind buffer_kind;
    void *buffer;
};

enum storage_control_request_type {
    STORAGE_CONTROL_NONE = 0,
    STORAGE_CONTROL_FINISH,
    STORAGE_CONTROL_ABORT,
};

struct storage_control_request {
    enum storage_control_request_type type;
    int32_t reason;
};

void storage_queue_reset(void);

bool storage_queue_submit(const struct storage_descriptor *descriptor);
bool storage_queue_pop_submit(struct storage_descriptor *descriptor);
bool storage_queue_has_pending_submit(void);
void storage_queue_drop_pending_submits(void);

bool storage_queue_return_buffer(enum storage_buffer_kind kind, void *buffer);
bool storage_queue_pop_return(struct storage_buffer_return *returned);
void storage_queue_drop_pending_returns(void);

uint16_t storage_queue_submit_depth(void);
uint16_t storage_queue_return_depth(void);
uint16_t storage_queue_submit_high_water(void);
uint16_t storage_queue_return_high_water(void);

void storage_control_reset(void);
void storage_control_publish(enum storage_control_request_type type, int32_t reason);
bool storage_control_snapshot(struct storage_control_request *request);

#endif // STORAGE_QUEUE_H
