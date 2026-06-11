#ifndef M10_CONFIG_H
#define M10_CONFIG_H

#include "ubx.h"
#include <stdint.h>

struct m10_ubx_io {
    struct gps_sensor *gps;
    struct ubx_transport *ubx;
    ubx_service_fn service;
    void *service_context;
};

bool m10_config_probe_link(const struct m10_ubx_io *io);
bool m10_config_log_receiver_version(const struct m10_ubx_io *io);
bool m10_config_set_uart_baud(const struct m10_ubx_io *io, uint target_baud);
bool m10_configure_receiver(const struct m10_ubx_io *io, uint16_t fix_interval_ms, bool gps_en, bool glonass_en,
                            bool galileo_en, bool bds_en, bool qzss_en);

#endif // M10_CONFIG_H
