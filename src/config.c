#include "config.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * Trim leading and trailing whitespace from a mutable string.
 */
static char *trim(char *s)
{
    char *end;

    while (isspace((unsigned char)*s)) {
        s++;
    }
    if (*s == '\0') {
        return s;
    }
    end = s + strlen(s) - 1;
    while (end > s && isspace((unsigned char)*end)) {
        *end = '\0';
        end--;
    }
    return s;
}

/**
 * Parse a positive integer configuration value.
 */
static int parse_int_value(const char *value, int min_value, int *out)
{
    char *end = NULL;
    long parsed;

    errno = 0;
    parsed = strtol(value, &end, 10);
    if (errno != 0 || end == value || *trim(end) != '\0' || parsed < min_value || parsed > 1000000L) {
        return -1;
    }
    *out = (int)parsed;
    return 0;
}

/**
 * Parse a non-negative floating point configuration value.
 */
static int parse_double_value(const char *value, double *out)
{
    char *end = NULL;
    double parsed;

    errno = 0;
    parsed = strtod(value, &end);
    if (errno != 0 || end == value || *trim(end) != '\0' || parsed < 0.0 || parsed > 1000000.0) {
        return -1;
    }
    *out = parsed;
    return 0;
}

/**
 * Parse an unsigned integer configuration value.
 */
static int parse_uint_value(const char *value, unsigned int *out)
{
    char *end = NULL;
    unsigned long parsed;

    errno = 0;
    parsed = strtoul(value, &end, 10);
    if (errno != 0 || end == value || *trim(end) != '\0' || parsed > 0xffffffffUL) {
        return -1;
    }
    *out = (unsigned int)parsed;
    return 0;
}

/**
 * Set one per-direction rate field by matching a key prefix.
 */
static int set_directional_rate(const char *key, const char *value, const char *prefix, double rates[DIR_COUNT])
{
    size_t len = strlen(prefix);
    direction_t dir;
    double parsed;

    if (strncmp(key, prefix, len) != 0 || key[len] != '_') {
        return 0;
    }
    if (strcmp(key + len + 1, "N") == 0) {
        dir = DIR_NORTH;
    } else if (strcmp(key + len + 1, "S") == 0) {
        dir = DIR_SOUTH;
    } else if (strcmp(key + len + 1, "E") == 0) {
        dir = DIR_EAST;
    } else if (strcmp(key + len + 1, "W") == 0) {
        dir = DIR_WEST;
    } else {
        return -1;
    }
    if (parse_double_value(value, &parsed) != 0) {
        return -1;
    }
    rates[dir] = parsed;
    return 1;
}

/**
 * Fill a configuration object with documented defaults.
 */
void config_set_defaults(config_t *cfg)
{
    int i;

    memset(cfg, 0, sizeof(*cfg));
    cfg->min_green_duration = DEFAULT_MIN_GREEN_DURATION;
    cfg->max_green_duration = DEFAULT_MAX_GREEN_DURATION;
    cfg->yellow_duration = DEFAULT_YELLOW_DURATION;
    cfg->all_red_duration = DEFAULT_ALL_RED_DURATION;
    cfg->pedestrian_crossing_duration = DEFAULT_PEDESTRIAN_CROSSING_DURATION;
    cfg->max_pedestrian_wait = DEFAULT_MAX_PEDESTRIAN_WAIT;
    cfg->emergency_response_deadline = DEFAULT_EMERGENCY_RESPONSE_DEADLINE;
    cfg->emergency_clear_duration = DEFAULT_EMERGENCY_CLEAR_DURATION;
    cfg->control_tick_ms = DEFAULT_CONTROL_TICK_MS;
    cfg->detector_tick_ms = DEFAULT_DETECTOR_TICK_MS;
    cfg->pedestrian_tick_ms = DEFAULT_PEDESTRIAN_TICK_MS;
    cfg->emergency_tick_ms = DEFAULT_EMERGENCY_TICK_MS;
    cfg->visualizer_refresh_ms = DEFAULT_VISUALIZER_REFRESH_MS;
    cfg->light_ack_timeout_ms = DEFAULT_LIGHT_ACK_TIMEOUT_MS;
    cfg->parent_poll_timeout_ms = DEFAULT_PARENT_POLL_TIMEOUT_MS;
    cfg->shutdown_timeout_ms = DEFAULT_SHUTDOWN_TIMEOUT_MS;
    cfg->max_visible_vehicles_per_lane = DEFAULT_MAX_VISIBLE_VEHICLES_PER_LANE;
    cfg->vehicle_departure_interval_ms = DEFAULT_VEHICLE_DEPARTURE_INTERVAL_MS;
    cfg->emergency_flash_period_ms = DEFAULT_EMERGENCY_FLASH_PERIOD_MS;
    cfg->pedestrian_walk_speed = DEFAULT_PEDESTRIAN_WALK_SPEED;
    cfg->event_feed_lines = DEFAULT_EVENT_FEED_LINES;
    cfg->window_width = DEFAULT_WINDOW_WIDTH;
    cfg->window_height = DEFAULT_WINDOW_HEIGHT;
    cfg->enable_visualizer = DEFAULT_ENABLE_VISUALIZER;
    cfg->rng_seed = DEFAULT_RNG_SEED;
    snprintf(cfg->log_file, sizeof(cfg->log_file), "%s", DEFAULT_LOG_FILE);
    for (i = 0; i < DIR_COUNT; i++) {
        cfg->vehicle_rate_per_min[i] = 6.0;
        cfg->vehicle_left_rate_per_min[i] = 2.0;
        cfg->pedestrian_rate_per_min[i] = 1.0;
        cfg->emergency_rate_per_min[i] = 0.05;
    }
}

/**
 * Apply one KEY=VALUE pair to a configuration object.
 */
static int apply_pair(config_t *cfg, const char *key, const char *value)
{
    int directional;

    directional = set_directional_rate(key, value, "VEHICLE_RATE", cfg->vehicle_rate_per_min);
    if (directional != 0) {
        return directional > 0 ? 0 : -1;
    }
    directional = set_directional_rate(key, value, "VEHICLE_LEFT_RATE", cfg->vehicle_left_rate_per_min);
    if (directional != 0) {
        return directional > 0 ? 0 : -1;
    }
    directional = set_directional_rate(key, value, "PEDESTRIAN_RATE", cfg->pedestrian_rate_per_min);
    if (directional != 0) {
        return directional > 0 ? 0 : -1;
    }
    directional = set_directional_rate(key, value, "EMERGENCY_RATE", cfg->emergency_rate_per_min);
    if (directional != 0) {
        return directional > 0 ? 0 : -1;
    }

    if (strcmp(key, "MIN_GREEN_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->min_green_duration);
    } else if (strcmp(key, "MAX_GREEN_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->max_green_duration);
    } else if (strcmp(key, "YELLOW_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->yellow_duration);
    } else if (strcmp(key, "ALL_RED_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->all_red_duration);
    } else if (strcmp(key, "PEDESTRIAN_CROSSING_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->pedestrian_crossing_duration);
    } else if (strcmp(key, "MAX_PEDESTRIAN_WAIT") == 0) {
        return parse_int_value(value, 1, &cfg->max_pedestrian_wait);
    } else if (strcmp(key, "EMERGENCY_RESPONSE_DEADLINE") == 0) {
        return parse_int_value(value, 1, &cfg->emergency_response_deadline);
    } else if (strcmp(key, "EMERGENCY_CLEAR_DURATION") == 0) {
        return parse_int_value(value, 1, &cfg->emergency_clear_duration);
    } else if (strcmp(key, "CONTROL_TICK_MS") == 0) {
        return parse_int_value(value, 10, &cfg->control_tick_ms);
    } else if (strcmp(key, "DETECTOR_TICK_MS") == 0) {
        return parse_int_value(value, 10, &cfg->detector_tick_ms);
    } else if (strcmp(key, "PEDESTRIAN_TICK_MS") == 0) {
        return parse_int_value(value, 10, &cfg->pedestrian_tick_ms);
    } else if (strcmp(key, "EMERGENCY_TICK_MS") == 0) {
        return parse_int_value(value, 10, &cfg->emergency_tick_ms);
    } else if (strcmp(key, "VISUALIZER_REFRESH_MS") == 0) {
        return parse_int_value(value, 10, &cfg->visualizer_refresh_ms);
    } else if (strcmp(key, "LIGHT_ACK_TIMEOUT_MS") == 0) {
        return parse_int_value(value, 100, &cfg->light_ack_timeout_ms);
    } else if (strcmp(key, "PARENT_POLL_TIMEOUT_MS") == 0) {
        return parse_int_value(value, 10, &cfg->parent_poll_timeout_ms);
    } else if (strcmp(key, "SHUTDOWN_TIMEOUT_MS") == 0) {
        return parse_int_value(value, 100, &cfg->shutdown_timeout_ms);
    } else if (strcmp(key, "MAX_VISIBLE_VEHICLES_PER_LANE") == 0) {
        return parse_int_value(value, 1, &cfg->max_visible_vehicles_per_lane);
    } else if (strcmp(key, "VEHICLE_DEPARTURE_INTERVAL_MS") == 0) {
        return parse_int_value(value, 100, &cfg->vehicle_departure_interval_ms);
    } else if (strcmp(key, "EMERGENCY_FLASH_PERIOD_MS") == 0) {
        return parse_int_value(value, 50, &cfg->emergency_flash_period_ms);
    } else if (strcmp(key, "PEDESTRIAN_WALK_SPEED") == 0) {
        return parse_double_value(value, &cfg->pedestrian_walk_speed);
    } else if (strcmp(key, "EVENT_FEED_LINES") == 0) {
        return parse_int_value(value, 1, &cfg->event_feed_lines);
    } else if (strcmp(key, "WINDOW_WIDTH") == 0) {
        return parse_int_value(value, 320, &cfg->window_width);
    } else if (strcmp(key, "WINDOW_HEIGHT") == 0) {
        return parse_int_value(value, 240, &cfg->window_height);
    } else if (strcmp(key, "ENABLE_VISUALIZER") == 0) {
        return parse_int_value(value, 0, &cfg->enable_visualizer);
    } else if (strcmp(key, "RNG_SEED") == 0) {
        return parse_uint_value(value, &cfg->rng_seed);
    } else if (strcmp(key, "LOG_FILE") == 0) {
        snprintf(cfg->log_file, sizeof(cfg->log_file), "%s", value);
        return 0;
    }

    return -2;
}

/**
 * Load and validate a KEY=VALUE configuration file.
 */
int config_load(const char *path, config_t *cfg, char *errbuf, size_t errbuf_len)
{
    FILE *fp;
    char line[512];
    int line_no = 0;

    config_set_defaults(cfg);
    fp = fopen(path, "r");
    if (fp == NULL) {
        snprintf(errbuf, errbuf_len, "cannot open %s: %s", path, strerror(errno));
        return -1;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *hash;
        char *eq;
        char *key;
        char *value;
        int rc;

        line_no++;
        hash = strchr(line, '#');
        if (hash != NULL) {
            *hash = '\0';
        }
        key = trim(line);
        if (*key == '\0') {
            continue;
        }
        eq = strchr(key, '=');
        if (eq == NULL) {
            snprintf(errbuf, errbuf_len, "line %d: expected KEY=VALUE", line_no);
            fclose(fp);
            return -1;
        }
        *eq = '\0';
        value = trim(eq + 1);
        key = trim(key);
        rc = apply_pair(cfg, key, value);
        if (rc == -2) {
            snprintf(errbuf, errbuf_len, "line %d: unknown key %s", line_no, key);
            fclose(fp);
            return -1;
        }
        if (rc != 0) {
            snprintf(errbuf, errbuf_len, "line %d: invalid value for %s", line_no, key);
            fclose(fp);
            return -1;
        }
    }
    fclose(fp);

    if (cfg->min_green_duration > cfg->max_green_duration) {
        snprintf(errbuf, errbuf_len, "MIN_GREEN_DURATION must be <= MAX_GREEN_DURATION");
        return -1;
    }
    if (cfg->event_feed_lines > MAX_EVENT_LINES) {
        cfg->event_feed_lines = MAX_EVENT_LINES;
    }
    if (cfg->max_visible_vehicles_per_lane > 20) {
        cfg->max_visible_vehicles_per_lane = 20;
    }
    if (cfg->pedestrian_walk_speed <= 0.0) {
        snprintf(errbuf, errbuf_len, "PEDESTRIAN_WALK_SPEED must be positive");
        return -1;
    }
    return 0;
}

/**
 * Print a compact configuration summary to stdout.
 */
void config_print(const config_t *cfg)
{
    printf("Traffic controller configuration:\n");
    printf("  green min/max: %d/%d s, yellow: %d s, all-red: %d s\n",
           cfg->min_green_duration, cfg->max_green_duration,
           cfg->yellow_duration, cfg->all_red_duration);
    printf("  pedestrian crossing/wait: %d/%d s\n",
           cfg->pedestrian_crossing_duration, cfg->max_pedestrian_wait);
    printf("  emergency deadline/clear: %d/%d s\n",
           cfg->emergency_response_deadline, cfg->emergency_clear_duration);
    printf("  visual queue cap/departure interval: %d/%d ms\n",
           cfg->max_visible_vehicles_per_lane, cfg->vehicle_departure_interval_ms);
    printf("  log file: %s\n", cfg->log_file);
}
