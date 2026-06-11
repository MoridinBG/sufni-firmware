#ifndef M10_H
#define M10_H

#include "gps_sensor.h"

void m10_init(struct gps_sensor *gps);
bool m10_configure(struct gps_sensor *gps, uint16_t fix_interval_ms, bool gps_en, bool glonass_en, bool galileo_en,
                   bool bds_en, bool qzss_en);
void m10_process(struct gps_sensor *gps);
void m10_send_command(struct gps_sensor *gps, const uint8_t *data, size_t len);
bool m10_hot_start(struct gps_sensor *gps);
bool m10_cold_start(struct gps_sensor *gps);
bool m10_power_on(struct gps_sensor *gps);
bool m10_power_off(struct gps_sensor *gps);

#endif // M10_H
