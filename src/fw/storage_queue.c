#include "storage_queue.h"

#include "hardware/sync.h"
#include "pico/critical_section.h"

#include <string.h>

#define STORAGE_SUBMIT_QUEUE_CAPACITY 16u
#define STORAGE_RETURN_QUEUE_CAPACITY 16u

struct storage_descriptor_ring {
    struct storage_descriptor items[STORAGE_SUBMIT_QUEUE_CAPACITY];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t high_water;
};

struct storage_return_ring {
    struct storage_buffer_return items[STORAGE_RETURN_QUEUE_CAPACITY];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint16_t high_water;
};

struct storage_control_mailbox {
    volatile uint32_t publish_generation;
    struct storage_control_request request;
};

static critical_section_t queue_lock;
static bool queue_lock_initialized;
static struct storage_descriptor_ring submit_ring;
static struct storage_return_ring return_ring;
static struct storage_control_mailbox control_mailbox;

static void storage_queue_ensure_initialized(void) {
    if (!queue_lock_initialized) {
        critical_section_init(&queue_lock);
        queue_lock_initialized = true;
    }
}

static uint16_t ring_next(uint16_t index, uint16_t capacity) { return (uint16_t)((index + 1u) % capacity); }

void storage_queue_reset(void) {
    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    memset(&submit_ring, 0, sizeof(submit_ring));
    memset(&return_ring, 0, sizeof(return_ring));
    __dmb();
    critical_section_exit(&queue_lock);
}

bool storage_queue_submit(const struct storage_descriptor *descriptor) {
    bool ok = false;

    if (descriptor == NULL) {
        return false;
    }

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    if (submit_ring.count < STORAGE_SUBMIT_QUEUE_CAPACITY) {
        submit_ring.items[submit_ring.head] = *descriptor;
        __dmb();
        submit_ring.head = ring_next(submit_ring.head, STORAGE_SUBMIT_QUEUE_CAPACITY);
        submit_ring.count++;
        if (submit_ring.count > submit_ring.high_water) {
            submit_ring.high_water = submit_ring.count;
        }
        ok = true;
    }
    critical_section_exit(&queue_lock);

    return ok;
}

bool storage_queue_pop_submit(struct storage_descriptor *descriptor) {
    bool ok = false;

    if (descriptor == NULL) {
        return false;
    }

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    if (submit_ring.count > 0) {
        __dmb();
        *descriptor = submit_ring.items[submit_ring.tail];
        submit_ring.tail = ring_next(submit_ring.tail, STORAGE_SUBMIT_QUEUE_CAPACITY);
        submit_ring.count--;
        ok = true;
    }
    critical_section_exit(&queue_lock);

    return ok;
}

bool storage_queue_has_pending_submit(void) {
    bool pending;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    pending = submit_ring.count > 0;
    critical_section_exit(&queue_lock);

    return pending;
}

void storage_queue_drop_pending_submits(void) {
    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    submit_ring.head = 0;
    submit_ring.tail = 0;
    submit_ring.count = 0;
    __dmb();
    critical_section_exit(&queue_lock);
}

bool storage_queue_return_buffer(enum storage_buffer_kind kind, void *buffer) {
    bool ok = false;

    if (kind == STORAGE_BUFFER_NONE || buffer == NULL) {
        return true;
    }

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    if (return_ring.count < STORAGE_RETURN_QUEUE_CAPACITY) {
        return_ring.items[return_ring.head] = (struct storage_buffer_return){
            .buffer_kind = kind,
            .buffer = buffer,
        };
        __dmb();
        return_ring.head = ring_next(return_ring.head, STORAGE_RETURN_QUEUE_CAPACITY);
        return_ring.count++;
        if (return_ring.count > return_ring.high_water) {
            return_ring.high_water = return_ring.count;
        }
        ok = true;
    }
    critical_section_exit(&queue_lock);

    return ok;
}

bool storage_queue_pop_return(struct storage_buffer_return *returned) {
    bool ok = false;

    if (returned == NULL) {
        return false;
    }

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    if (return_ring.count > 0) {
        __dmb();
        *returned = return_ring.items[return_ring.tail];
        return_ring.tail = ring_next(return_ring.tail, STORAGE_RETURN_QUEUE_CAPACITY);
        return_ring.count--;
        ok = true;
    }
    critical_section_exit(&queue_lock);

    return ok;
}

void storage_queue_drop_pending_returns(void) {
    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    return_ring.head = 0;
    return_ring.tail = 0;
    return_ring.count = 0;
    __dmb();
    critical_section_exit(&queue_lock);
}

uint16_t storage_queue_submit_depth(void) {
    uint16_t depth;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    depth = submit_ring.count;
    critical_section_exit(&queue_lock);

    return depth;
}

uint16_t storage_queue_return_depth(void) {
    uint16_t depth;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    depth = return_ring.count;
    critical_section_exit(&queue_lock);

    return depth;
}

uint16_t storage_queue_submit_high_water(void) {
    uint16_t high_water;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    high_water = submit_ring.high_water;
    critical_section_exit(&queue_lock);

    return high_water;
}

uint16_t storage_queue_return_high_water(void) {
    uint16_t high_water;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    high_water = return_ring.high_water;
    critical_section_exit(&queue_lock);

    return high_water;
}

void storage_control_reset(void) {
    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    control_mailbox.publish_generation = 0;
    control_mailbox.request = (struct storage_control_request){
        .type = STORAGE_CONTROL_NONE,
        .reason = 0,
    };
    __dmb();
    critical_section_exit(&queue_lock);
}

void storage_control_publish(enum storage_control_request_type type, int32_t reason) {
    uint32_t write_generation;

    storage_queue_ensure_initialized();

    critical_section_enter_blocking(&queue_lock);
    write_generation = control_mailbox.publish_generation + 1u;
    control_mailbox.publish_generation = write_generation;
    __dmb();
    control_mailbox.request = (struct storage_control_request){
        .type = type,
        .reason = reason,
    };
    __dmb();
    control_mailbox.publish_generation = write_generation + 1u;
    critical_section_exit(&queue_lock);
}

bool storage_control_snapshot(struct storage_control_request *request) {
    uint32_t before_generation;
    uint32_t after_generation;

    if (request == NULL) {
        return false;
    }

    storage_queue_ensure_initialized();

    do {
        before_generation = control_mailbox.publish_generation;
        if ((before_generation & 1u) != 0u) {
            continue;
        }

        __dmb();
        *request = control_mailbox.request;
        __dmb();

        after_generation = control_mailbox.publish_generation;
    } while (before_generation != after_generation || (after_generation & 1u) != 0u);

    return true;
}
