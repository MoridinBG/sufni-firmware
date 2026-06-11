#include "m10_config.h"
#include "../../util/log.h"
#include "pico/time.h"
#include <string.h>

#define M10_MIN_FIX_INTERVAL_MS 100
#define M10_MAX_FIX_INTERVAL_MS 1000

#define M10_CFG_LAYER_RAM    0x01
#define M10_VALGET_LAYER_RAM 0x00

#define M10_CFG_KEY_UART1_BAUDRATE       0x40520001u
#define M10_CFG_KEY_UART1_ENABLED        0x10520005u
#define M10_CFG_KEY_UART1INPROT_UBX      0x10730001u
#define M10_CFG_KEY_UART1INPROT_NMEA     0x10730002u
#define M10_CFG_KEY_UART1OUTPROT_UBX     0x10740001u
#define M10_CFG_KEY_UART1OUTPROT_NMEA    0x10740002u
#define M10_CFG_KEY_RATE_MEAS            0x30210001u
#define M10_CFG_KEY_RATE_NAV             0x30210002u
#define M10_CFG_KEY_RATE_TIMEREF         0x20210003u
#define M10_CFG_KEY_NAVSPG_DYNMODEL      0x20110021u
#define M10_CFG_KEY_MSGOUT_NAV_PVT_UART1 0x20910007u
#define M10_CFG_KEY_MSGOUT_NAV_SAT_UART1 0x20910016u
#define M10_CFG_KEY_SIGNAL_GPS_ENA       0x1031001fu
#define M10_CFG_KEY_SIGNAL_GPS_L1CA_ENA  0x10310001u
#define M10_CFG_KEY_SIGNAL_SBAS_ENA      0x10310020u
#define M10_CFG_KEY_SIGNAL_SBAS_L1CA_ENA 0x10310005u
#define M10_CFG_KEY_SIGNAL_GAL_ENA       0x10310021u
#define M10_CFG_KEY_SIGNAL_GAL_E1_ENA    0x10310007u
#define M10_CFG_KEY_SIGNAL_BDS_ENA       0x10310022u
#define M10_CFG_KEY_SIGNAL_BDS_B1_ENA    0x1031000du
#define M10_CFG_KEY_SIGNAL_QZSS_ENA      0x10310024u
#define M10_CFG_KEY_SIGNAL_QZSS_L1CA_ENA 0x10310012u
#define M10_CFG_KEY_SIGNAL_GLO_ENA       0x10310025u
#define M10_CFG_KEY_SIGNAL_GLO_L1_ENA    0x10310018u

struct m10_cfg_key {
    const char *name;
    uint32_t key;
};

struct m10_cfg_value {
    uint32_t key;
    uint64_t value;
};

static const struct m10_cfg_key m10_verify_keys[] = {
    {"UART1_BAUDRATE", M10_CFG_KEY_UART1_BAUDRATE},
    {"UART1OUT_NMEA", M10_CFG_KEY_UART1OUTPROT_NMEA},
    {"RATE_MEAS", M10_CFG_KEY_RATE_MEAS},
    {"RATE_NAV", M10_CFG_KEY_RATE_NAV},
    {"RATE_TIMEREF", M10_CFG_KEY_RATE_TIMEREF},
    {"NAVSPG_DYNMODEL", M10_CFG_KEY_NAVSPG_DYNMODEL},
    {"MSGOUT_NAV_PVT_UART1", M10_CFG_KEY_MSGOUT_NAV_PVT_UART1},
    {"SIGNAL_GPS_ENA", M10_CFG_KEY_SIGNAL_GPS_ENA},
    {"SIGNAL_GAL_ENA", M10_CFG_KEY_SIGNAL_GAL_ENA},
    {"SIGNAL_BDS_ENA", M10_CFG_KEY_SIGNAL_BDS_ENA},
    {"SIGNAL_QZSS_ENA", M10_CFG_KEY_SIGNAL_QZSS_ENA},
    {"SIGNAL_GLO_ENA", M10_CFG_KEY_SIGNAL_GLO_ENA},
};

static void m10_service_for_ms(const struct m10_ubx_io *io, uint32_t window_ms) {
    absolute_time_t deadline = make_timeout_time_ms(window_ms);
    while (!time_reached(deadline)) {
        io->service(io->service_context);
        tight_loop_contents();
    }
}

static bool m10_send_cmd_wait(const struct m10_ubx_io *io, uint8_t cls, uint8_t id, const uint8_t *payload,
                              uint16_t len, uint32_t timeout_ms) {
    enum ubx_ack_result result =
        ubx_send_ack_wait(io->ubx, io->gps, cls, id, payload, len, io->service, io->service_context, timeout_ms);
    if (result != UBX_ACK_ACK) {
        LOG("M10", "UBX %02X-%02X %s\n", cls, id, result == UBX_ACK_NACK ? "NACK" : "ACK timeout");
    }
    return result == UBX_ACK_ACK;
}

static int m10_poll_response(const struct m10_ubx_io *io, uint8_t cls, uint8_t id, const uint8_t *req_payload,
                             uint16_t req_len, uint8_t *out_buf, uint16_t out_cap, uint32_t timeout_ms) {
    int payload_len = ubx_poll_response(io->ubx, io->gps, cls, id, req_payload, req_len, out_buf, out_cap, io->service,
                                        io->service_context, timeout_ms);
    if (payload_len < 0) {
        LOG("M10", "UBX %02X-%02X poll timeout\n", cls, id);
        return 0;
    }

    m10_service_for_ms(io, 10);
    return payload_len;
}

static uint8_t m10_cfg_value_size(uint32_t key) {
    switch ((key >> 28) & 0x0fu) {
        case 1:
        case 2:
            return 1;
        case 3:
            return 2;
        case 4:
            return 4;
        case 5:
            return 8;
        default:
            return 0;
    }
}

static const char *m10_cfg_key_name(uint32_t key) {
    for (size_t i = 0; i < sizeof(m10_verify_keys) / sizeof(m10_verify_keys[0]); i++) {
        if (m10_verify_keys[i].key == key) {
            return m10_verify_keys[i].name;
        }
    }
    return "UNKNOWN";
}

static uint64_t m10_cfg_read_value(const uint8_t *payload, uint16_t offset, uint8_t value_size) {
    uint64_t value = 0;
    for (uint8_t i = 0; i < value_size; i++) { value |= (uint64_t)payload[offset + i] << (8u * i); }
    return value;
}

static bool m10_cfg_append_key(uint8_t *payload, size_t payload_cap, uint16_t *offset, uint32_t key) {
    if ((size_t)*offset + 4 > payload_cap) {
        return false;
    }

    ubx_write_u32(payload, *offset, key);
    *offset += 4;
    return true;
}

static bool m10_cfg_append_value(uint8_t *payload, size_t payload_cap, uint16_t *offset, uint32_t key, uint64_t value) {
    uint8_t value_size = m10_cfg_value_size(key);
    if (value_size == 0 || (size_t)*offset + 4 + value_size > payload_cap) {
        return false;
    }

    ubx_write_u32(payload, *offset, key);
    *offset += 4;
    for (uint8_t i = 0; i < value_size; i++) { payload[*offset + i] = (uint8_t)(value >> (8u * i)); }
    *offset += value_size;
    return true;
}

static bool m10_cfg_valget(const struct m10_ubx_io *io, const struct m10_cfg_key *keys, size_t key_count,
                           uint8_t *out_buf, uint16_t out_cap, int *out_len) {
    uint8_t request[96] = {0};
    uint16_t request_len = 4;
    request[0] = 0;
    request[1] = M10_VALGET_LAYER_RAM;

    for (size_t i = 0; i < key_count; i++) {
        if (!m10_cfg_append_key(request, sizeof(request), &request_len, keys[i].key)) {
            LOG("M10", "VALGET request overflow\n");
            return false;
        }
    }

    int response_len =
        m10_poll_response(io, UBX_CLASS_CFG, UBX_ID_CFG_VALGET, request, request_len, out_buf, out_cap, 1500);
    if (response_len < 4) {
        LOG("M10", "VALGET failed len=%d\n", response_len);
        return false;
    }

    *out_len = response_len;
    return true;
}

static bool m10_cfg_valset_ram(const struct m10_ubx_io *io, const struct m10_cfg_value *values, size_t value_count,
                               bool wait_for_ack) {
    uint8_t payload[160] = {0};
    uint16_t payload_len = 4;
    payload[0] = 0;
    payload[1] = M10_CFG_LAYER_RAM;

    for (size_t i = 0; i < value_count; i++) {
        if (!m10_cfg_append_value(payload, sizeof(payload), &payload_len, values[i].key, values[i].value)) {
            LOG("M10", "VALSET payload overflow at %s\n", m10_cfg_key_name(values[i].key));
            return false;
        }
    }

    LOG("M10", "VALSET RAM items=%u len=%u\n", (unsigned)value_count, payload_len);
    if (!wait_for_ack) {
        ubx_send(io->gps, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, payload, payload_len);
        return true;
    }
    return m10_send_cmd_wait(io, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, payload, payload_len, 2000);
}

static bool m10_cfg_log_values(const char *label, const uint8_t *payload, int payload_len) {
    if (payload_len < 4) {
        return false;
    }

    LOG("M10", "VALGET %s: version=%u layer=%u position=%u len=%d\n", label, payload[0], payload[1],
        ubx_read_u16(payload, 2), payload_len);

    uint16_t offset = 4;
    while (offset + 4 <= (uint16_t)payload_len) {
        uint32_t key = ubx_read_u32(payload, offset);
        uint8_t value_size = m10_cfg_value_size(key);
        offset += 4;
        if (value_size == 0 || offset + value_size > (uint16_t)payload_len) {
            LOG("M10", "VALGET malformed key=0x%08lx size=%u offset=%u len=%d\n", (unsigned long)key, value_size,
                offset, payload_len);
            return false;
        }

        uint64_t value = m10_cfg_read_value(payload, offset, value_size);
        LOG("M10", "CFG %s 0x%08lx=%lu\n", m10_cfg_key_name(key), (unsigned long)key, (unsigned long)value);
        offset += value_size;
    }

    return offset == (uint16_t)payload_len;
}

static void m10_copy_mon_ver_field(char *dst, size_t dst_size, const uint8_t *src, size_t src_size) {
    size_t pos = 0;
    while (pos + 1 < dst_size && pos < src_size && src[pos] != '\0') {
        uint8_t byte = src[pos];
        dst[pos] = (byte >= 0x20 && byte <= 0x7e) ? (char)byte : '.';
        pos++;
    }
    dst[pos] = '\0';
}

static uint16_t m10_clamp_fix_interval(uint16_t fix_interval_ms) {
    if (fix_interval_ms < M10_MIN_FIX_INTERVAL_MS) {
        return M10_MIN_FIX_INTERVAL_MS;
    }
    if (fix_interval_ms > M10_MAX_FIX_INTERVAL_MS) {
        return M10_MAX_FIX_INTERVAL_MS;
    }
    return fix_interval_ms;
}

bool m10_config_probe_link(const struct m10_ubx_io *io) {
    static const struct m10_cfg_key rate_key[] = {{"RATE_MEAS", M10_CFG_KEY_RATE_MEAS}};
    uint8_t payload[16];
    int response_len = 0;
    bool ok =
        m10_cfg_valget(io, rate_key, sizeof(rate_key) / sizeof(rate_key[0]), payload, sizeof(payload), &response_len);
    if (ok) {
        LOG("M10", "VALGET probe OK at baud=%u\n", io->gps->comm.uart.baudrate);
    }
    return ok;
}

bool m10_config_log_receiver_version(const struct m10_ubx_io *io) {
    uint8_t payload[UBX_MAX_PAYLOAD];
    int response_len = m10_poll_response(io, UBX_CLASS_MON, UBX_ID_MON_VER, NULL, 0, payload, sizeof(payload), 1000);
    if (response_len < 40 || response_len > (int)sizeof(payload)) {
        LOG("M10", "MON-VER poll failed or returned invalid length=%d\n", response_len);
        return false;
    }

    char sw[31];
    char hw[11];
    m10_copy_mon_ver_field(sw, sizeof(sw), payload, 30);
    m10_copy_mon_ver_field(hw, sizeof(hw), &payload[30], 10);
    LOG("M10", "MON-VER sw=%s hw=%s\n", sw, hw);

    for (uint16_t offset = 40; offset + 30 <= (uint16_t)response_len; offset += 30) {
        char ext[31];
        m10_copy_mon_ver_field(ext, sizeof(ext), &payload[offset], 30);
        if (ext[0] != '\0') {
            LOG("M10", "MON-VER ext=%s\n", ext);
        }
    }

    return true;
}

bool m10_config_set_uart_baud(const struct m10_ubx_io *io, uint target_baud) {
    const struct m10_cfg_value values[] = {
        {M10_CFG_KEY_UART1_BAUDRATE, target_baud},
    };

    LOG("M10", "Switch UART baud %u -> %u\n", io->gps->comm.uart.baudrate, target_baud);
    return m10_cfg_valset_ram(io, values, sizeof(values) / sizeof(values[0]), false);
}

bool m10_configure_receiver(const struct m10_ubx_io *io, uint16_t fix_interval_ms, bool gps_en, bool glonass_en,
                            bool galileo_en, bool bds_en, bool qzss_en) {
    uint16_t meas_rate_ms = m10_clamp_fix_interval(fix_interval_ms);
    const struct m10_cfg_value values[] = {
        {M10_CFG_KEY_UART1_ENABLED, 1},
        {M10_CFG_KEY_UART1_BAUDRATE, io->gps->comm.uart.baudrate},
        {M10_CFG_KEY_UART1INPROT_UBX, 1},
        {M10_CFG_KEY_UART1INPROT_NMEA, 0},
        {M10_CFG_KEY_UART1OUTPROT_UBX, 1},
        {M10_CFG_KEY_UART1OUTPROT_NMEA, 0},
        {M10_CFG_KEY_RATE_MEAS, meas_rate_ms},
        {M10_CFG_KEY_RATE_NAV, 1},
        {M10_CFG_KEY_RATE_TIMEREF, 0},
        {M10_CFG_KEY_NAVSPG_DYNMODEL, 4},
        {M10_CFG_KEY_MSGOUT_NAV_PVT_UART1, 1},
        {M10_CFG_KEY_MSGOUT_NAV_SAT_UART1, 0},
        {M10_CFG_KEY_SIGNAL_GPS_ENA, gps_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_GPS_L1CA_ENA, gps_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_SBAS_ENA, 0},
        {M10_CFG_KEY_SIGNAL_SBAS_L1CA_ENA, 0},
        {M10_CFG_KEY_SIGNAL_GAL_ENA, galileo_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_GAL_E1_ENA, galileo_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_BDS_ENA, bds_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_BDS_B1_ENA, bds_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_QZSS_ENA, qzss_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_QZSS_L1CA_ENA, qzss_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_GLO_ENA, glonass_en ? 1u : 0u},
        {M10_CFG_KEY_SIGNAL_GLO_L1_ENA, glonass_en ? 1u : 0u},
    };

    LOG("M10", "Configure RAM: fix=%ums gps=%d glo=%d gal=%d bds=%d qzss=%d\n", meas_rate_ms, gps_en, glonass_en,
        galileo_en, bds_en, qzss_en);
    if (!m10_cfg_valset_ram(io, values, sizeof(values) / sizeof(values[0]), true)) {
        return false;
    }

    uint8_t payload[UBX_MAX_PAYLOAD];
    int response_len = 0;
    if (m10_cfg_valget(io, m10_verify_keys, sizeof(m10_verify_keys) / sizeof(m10_verify_keys[0]), payload,
                       sizeof(payload), &response_len)) {
        m10_cfg_log_values("configured", payload, response_len);
    }

    return true;
}
