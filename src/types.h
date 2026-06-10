#ifndef TYPES_H
#define TYPES_H

#include <signal.h>
#include <stddef.h>
#include <sys/types.h>

#define DIR_COUNT 4
#define CHILD_COUNT 10
#define MAX_LOG_TEXT 192
#define MAX_SOURCE_TEXT 32
#define MAX_PATH_TEXT 256
#define MAX_EVENT_LINES 16
#define EVENT_LINE_TEXT 192

typedef enum {
    DIR_NORTH = 0,
    DIR_SOUTH = 1,
    DIR_EAST = 2,
    DIR_WEST = 3
} direction_t;

typedef enum {
    LIGHT_RED = 0,
    LIGHT_YELLOW = 1,
    LIGHT_GREEN = 2
} light_state_t;

typedef enum {
    PHASE_ALL_RED = 0,
    PHASE_NS_STRAIGHT_GREEN = 1,
    PHASE_NS_LEFT_GREEN = 2,
    PHASE_NS_YELLOW = 3,
    PHASE_EW_STRAIGHT_GREEN = 4,
    PHASE_EW_LEFT_GREEN = 5,
    PHASE_EW_YELLOW = 6,
    PHASE_EMERGENCY_GREEN = 7,
    PHASE_SHUTDOWN = 8
} phase_t;

typedef enum {
    MOV_STRAIGHT_RIGHT = 0,
    MOV_LEFT = 1,
    MOV_COUNT = 2
} movement_t;

typedef enum {
    EVENT_NONE = 0,
    EVENT_VEHICLE = 1,
    EVENT_PEDESTRIAN = 2,
    EVENT_EMERGENCY = 3,
    EVENT_LIGHT_COMMAND = 4,
    EVENT_LIGHT_ACK = 5,
    EVENT_LOG = 6,
    EVENT_SHUTDOWN = 7
} event_kind_t;

typedef struct {
    light_state_t lights[DIR_COUNT];
    light_state_t left_lights[DIR_COUNT];
    phase_t active_phase;
    int pending_vehicles[DIR_COUNT];
    int pending_left_vehicles[DIR_COUNT];
    int pending_pedestrians[DIR_COUNT];
    int walk_active[DIR_COUNT];
    long long pedestrian_request_ms[DIR_COUNT];
    long long pedestrian_walk_start_ms[DIR_COUNT];
    long long pedestrian_walk_end_ms[DIR_COUNT];
    int emergency_pending[DIR_COUNT];
    long long emergency_request_ms[DIR_COUNT];
    int emergency_active;
    direction_t emergency_dir;
    long long emergency_active_start_ms;
    long long emergency_active_end_ms;
    int countdown_sec;
    long long phase_start_ms;
    long long phase_end_ms;
    unsigned int transition_seq;
    volatile sig_atomic_t shutdown_requested;
} system_state_t;

typedef struct {
    long mtype;
    int kind;
    int direction;
    int movement;
    int value;
    int level;
    pid_t sender_pid;
    long long created_ms;
    char source[MAX_SOURCE_TEXT];
    char text[MAX_LOG_TEXT];
} ipc_message_t;

typedef struct {
    pid_t pid;
    char name[MAX_SOURCE_TEXT];
} child_info_t;

const char *direction_name(direction_t dir);
const char *direction_short_name(direction_t dir);
const char *light_state_name(light_state_t state);
const char *phase_name(phase_t phase);
const char *movement_name(movement_t movement);
const char *movement_short_name(movement_t movement);
int direction_from_key(int key, direction_t *dir);
int pair_for_direction(direction_t dir);

#endif
