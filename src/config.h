#ifndef CONFIG_H
#define CONFIG_H

#include "types.h"

#define DEFAULT_MIN_GREEN_DURATION 10
#define DEFAULT_MAX_GREEN_DURATION 30
#define DEFAULT_YELLOW_DURATION 3
#define DEFAULT_ALL_RED_DURATION 2
#define DEFAULT_PEDESTRIAN_CROSSING_DURATION 8
#define DEFAULT_MAX_PEDESTRIAN_WAIT 60
#define DEFAULT_EMERGENCY_RESPONSE_DEADLINE 5
#define DEFAULT_EMERGENCY_CLEAR_DURATION 8
#define DEFAULT_CONTROL_TICK_MS 100
#define DEFAULT_DETECTOR_TICK_MS 250
#define DEFAULT_PEDESTRIAN_TICK_MS 250
#define DEFAULT_EMERGENCY_TICK_MS 250
#define DEFAULT_VISUALIZER_REFRESH_MS 50
#define DEFAULT_LIGHT_ACK_TIMEOUT_MS 2000
#define DEFAULT_PARENT_POLL_TIMEOUT_MS 200
#define DEFAULT_SHUTDOWN_TIMEOUT_MS 5000
#define DEFAULT_MAX_VISIBLE_VEHICLES_PER_LANE 10
#define DEFAULT_VEHICLE_DEPARTURE_INTERVAL_MS 1000
#define DEFAULT_EMERGENCY_FLASH_PERIOD_MS 300
#define DEFAULT_PEDESTRIAN_WALK_SPEED 1.0
#define DEFAULT_EVENT_FEED_LINES 10
#define DEFAULT_WINDOW_WIDTH 900
#define DEFAULT_WINDOW_HEIGHT 700
#define DEFAULT_ENABLE_VISUALIZER 1
#define DEFAULT_RNG_SEED 4330U
#define DEFAULT_LOG_FILE "events.log"

typedef struct {
    int min_green_duration;
    int max_green_duration;
    int yellow_duration;
    int all_red_duration;
    int pedestrian_crossing_duration;
    int max_pedestrian_wait;
    int emergency_response_deadline;
    int emergency_clear_duration;
    int control_tick_ms;
    int detector_tick_ms;
    int pedestrian_tick_ms;
    int emergency_tick_ms;
    int visualizer_refresh_ms;
    int light_ack_timeout_ms;
    int parent_poll_timeout_ms;
    int shutdown_timeout_ms;
    int max_visible_vehicles_per_lane;
    int vehicle_departure_interval_ms;
    int emergency_flash_period_ms;
    double pedestrian_walk_speed;
    int event_feed_lines;
    int window_width;
    int window_height;
    int enable_visualizer;
    double vehicle_rate_per_min[DIR_COUNT];
    double vehicle_left_rate_per_min[DIR_COUNT];
    double pedestrian_rate_per_min[DIR_COUNT];
    double emergency_rate_per_min[DIR_COUNT];
    unsigned int rng_seed;
    char log_file[MAX_PATH_TEXT];
} config_t;

void config_set_defaults(config_t *cfg);
int config_load(const char *path, config_t *cfg, char *errbuf, size_t errbuf_len);
void config_print(const config_t *cfg);

#endif
