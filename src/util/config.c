#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cyw43_country.h"

#include "config.h"
#include "ff_stdio.h"

#define CONFIG_FILE_NAME            "CONFIG"
#define CONFIG_DEFAULT_COUNTRY_CODE "HU"
#define CONFIG_DEFAULT_INITIALIZER                                                                                     \
    {                                                                                                                  \
        .wifi_mode = WIFI_MODE_STA,                                                                                    \
        .sta_ssid = "sst",                                                                                             \
        .sta_psk = "changemeplease",                                                                                   \
        .ap_ssid = "SufniDAQ",                                                                                         \
        .ap_psk = "changemeplease",                                                                                    \
        .ntp_server = "pool.ntp.org",                                                                                  \
        .country = CYW43_COUNTRY_HUNGARY,                                                                              \
        .timezone = "UTC0",                                                                                            \
        .travel_sample_rate = 200,                                                                                     \
        .imu_sample_rate = 200,                                                                                        \
        .gps_sample_rate = 3,                                                                                          \
        .temperature_period_seconds = 30,                                                                              \
    }

struct config config = CONFIG_DEFAULT_INITIALIZER;

static void copy_config_string(char *dest, size_t dest_size, const char *src) {
    if (dest_size == 0) {
        return;
    }
    strncpy(dest, src, dest_size - 1);
    dest[dest_size - 1] = 0;
}

static void reset_config_defaults(struct config *cfg) { *cfg = (struct config)CONFIG_DEFAULT_INITIALIZER; }

static char *trim_config_token(char *token) {
    if (token == NULL) {
        return NULL;
    }

    while (*token == ' ' || *token == '\t') { token++; }

    char *end = token + strlen(token);
    while (end > token && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r' || end[-1] == '\n')) { end--; }
    *end = 0;
    return token;
}

static void resolve_timezone_string(struct config *cfg, const char *tz) {
    copy_config_string(cfg->timezone, sizeof(cfg->timezone), tz);

    FIL zones_fil;
    FRESULT fr = f_open(&zones_fil, "zones.csv", FA_OPEN_EXISTING | FA_READ);
    if (fr == FR_OK || fr == FR_EXIST) {
        char line[128];
        while (f_gets(line, sizeof(line), &zones_fil) != NULL) {
            char *key = strtok(line, ",\"");
            char *value = strtok(NULL, ",\"");
            if (key == NULL || value == NULL) {
                continue;
            }
            value[strcspn(value, "\r\n")] = 0;
            if (strcmp(key, tz) == 0) {
                copy_config_string(cfg->timezone, sizeof(cfg->timezone), value);
                break;
            }
        }
    }
    f_close(&zones_fil);
}

static bool parse_wifi_mode_value(struct config *cfg, const char *value) {
    if (strcmp(value, "STA") == 0) {
        cfg->wifi_mode = WIFI_MODE_STA;
        return true;
    }
    if (strcmp(value, "AP") == 0) {
        cfg->wifi_mode = WIFI_MODE_AP;
        return true;
    }
    return false;
}

static bool parse_country_value(struct config *cfg, const char *value) {
    if (strlen(value) < 2) {
        return false;
    }
    cfg->country = CYW43_COUNTRY(value[0], value[1], 0);
    return true;
}

static bool parse_nonzero_uint16_value(uint16_t *out, const char *value) {
    char *end = NULL;
    unsigned long parsed = strtoul(value, &end, 10);
    if (end == value || parsed == 0 || parsed > UINT16_MAX) {
        return false;
    }
    *out = (uint16_t)parsed;
    return true;
}

static bool validate_config(const struct config *cfg) {
    if (cfg->wifi_mode == WIFI_MODE_STA) {
        return cfg->sta_ssid[0] != 0 && cfg->sta_psk[0] != 0;
    }
    if (cfg->wifi_mode == WIFI_MODE_AP) {
        return cfg->ap_ssid[0] != 0 && strlen(cfg->ap_psk) >= 8;
    }
    return false;
}

static const char *wifi_mode_to_string(enum wifi_mode mode) { return mode == WIFI_MODE_AP ? "AP" : "STA"; }

static void country_to_string(uint32_t country, char out[3]) {
    char first = (char)(country & 0xffu);
    char second = (char)((country >> 8) & 0xffu);

    if (first < 'A' || first > 'Z' || second < 'A' || second > 'Z') {
        first = CONFIG_DEFAULT_COUNTRY_CODE[0];
        second = CONFIG_DEFAULT_COUNTRY_CODE[1];
    }

    out[0] = first;
    out[1] = second;
    out[2] = 0;
}

static bool config_write_file(const char *path, const struct config *cfg) {
    FIL config_fil;
    char country[3];
    char contents[1024];

    if (path == NULL || cfg == NULL) {
        return false;
    }

    country_to_string(cfg->country, country);

    int length = snprintf(contents, sizeof(contents),
                          "WIFI_MODE=%s\n"
                          "STA_SSID=%s\n"
                          "STA_PSK=%s\n"
                          "AP_SSID=%s\n"
                          "AP_PSK=%s\n"
                          "NTP_SERVER=%s\n"
                          "COUNTRY=%s\n"
                          "TIMEZONE=%s\n"
                          "TRAVEL_SAMPLE_RATE=%u\n"
                          "IMU_SAMPLE_RATE=%u\n"
                          "GPS_SAMPLE_RATE=%u\n"
                          "TEMPERATURE_PERIOD=%u\n",
                          wifi_mode_to_string(cfg->wifi_mode), cfg->sta_ssid, cfg->sta_psk, cfg->ap_ssid, cfg->ap_psk,
                          cfg->ntp_server, country, cfg->timezone, (unsigned)cfg->travel_sample_rate,
                          (unsigned)cfg->imu_sample_rate, (unsigned)cfg->gps_sample_rate,
                          (unsigned)cfg->temperature_period_seconds);
    if (length < 0 || (size_t)length >= sizeof(contents)) {
        return false;
    }

    FRESULT fr = f_open(&config_fil, path, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) {
        return false;
    }

    UINT bytes_written = 0;
    fr = f_write(&config_fil, contents, (UINT)length, &bytes_written);
    FRESULT close_fr = f_close(&config_fil);

    return fr == FR_OK && close_fr == FR_OK && bytes_written == (UINT)length;
}

bool config_load_file(const char *path, struct config *out) {
    FIL config_fil;
    struct config parsed;
    bool parse_ok = true;

    if (path == NULL || out == NULL) {
        return false;
    }

    reset_config_defaults(&parsed);

    FRESULT fr = f_open(&config_fil, path, FA_OPEN_EXISTING | FA_READ);
    if (!(fr == FR_OK || fr == FR_EXIST)) {
        return false;
    }

    char line[300];
    while (f_gets(line, 300, &config_fil) != NULL) {
        char *key = strtok(line, "=");
        char *value = strtok(NULL, "=");

        if (key == NULL || value == NULL) {
            continue;
        }

        key = trim_config_token(key);
        value = trim_config_token(value);

        if (strcmp(key, "WIFI_MODE") == 0) {
            parse_ok = parse_wifi_mode_value(&parsed, value) && parse_ok;
        } else if (strcmp(key, "SSID") == 0 || strcmp(key, "STA_SSID") == 0) {
            copy_config_string(parsed.sta_ssid, sizeof(parsed.sta_ssid), value);
        } else if (strcmp(key, "PSK") == 0 || strcmp(key, "STA_PSK") == 0) {
            copy_config_string(parsed.sta_psk, sizeof(parsed.sta_psk), value);
        } else if (strcmp(key, "AP_SSID") == 0) {
            copy_config_string(parsed.ap_ssid, sizeof(parsed.ap_ssid), value);
        } else if (strcmp(key, "AP_PSK") == 0) {
            copy_config_string(parsed.ap_psk, sizeof(parsed.ap_psk), value);
        } else if (strcmp(key, "NTP_SERVER") == 0) {
            copy_config_string(parsed.ntp_server, sizeof(parsed.ntp_server), value);
        } else if (strcmp(key, "COUNTRY") == 0) {
            parse_ok = parse_country_value(&parsed, value) && parse_ok;
        } else if (strcmp(key, "TIMEZONE") == 0) {
            resolve_timezone_string(&parsed, value);
        } else if (strcmp(key, "TRAVEL_SAMPLE_RATE") == 0) {
            parse_ok = parse_nonzero_uint16_value(&parsed.travel_sample_rate, value) && parse_ok;
        } else if (strcmp(key, "IMU_SAMPLE_RATE") == 0) {
            parse_ok = parse_nonzero_uint16_value(&parsed.imu_sample_rate, value) && parse_ok;
        } else if (strcmp(key, "GPS_SAMPLE_RATE") == 0) {
            parse_ok = parse_nonzero_uint16_value(&parsed.gps_sample_rate, value) && parse_ok;
        } else if (strcmp(key, "TEMPERATURE_PERIOD") == 0) {
            parse_ok = parse_nonzero_uint16_value(&parsed.temperature_period_seconds, value) && parse_ok;
        }
    }

    f_close(&config_fil);

    if (!parse_ok || !validate_config(&parsed)) {
        return false;
    }

    *out = parsed;
    return true;
}

bool config_commit_staged_file(const char *staged_path) {
    if (staged_path == NULL) {
        return false;
    }

    if (ff_rename(staged_path, "CONFIG", 1) != 0) {
        return false;
    }

    return true;
}

void config_apply_snapshot(const struct config *snapshot) {
    if (snapshot == NULL) {
        return;
    }

    config = *snapshot;
}

bool load_config() {
    struct config snapshot;

    reset_config_defaults(&config);
    FRESULT fr = f_stat(CONFIG_FILE_NAME, NULL);
    if (fr == FR_NO_FILE || fr == FR_NO_PATH) {
        return config_write_file(CONFIG_FILE_NAME, &config);
    }
    if (fr != FR_OK) {
        return false;
    }

    if (!config_load_file(CONFIG_FILE_NAME, &snapshot)) {
        return false;
    }

    config_apply_snapshot(&snapshot);
    return true;
}
