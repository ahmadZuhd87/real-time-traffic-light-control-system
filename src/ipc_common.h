#ifndef IPC_COMMON_H
#define IPC_COMMON_H

#include <stdarg.h>
#include <sys/types.h>

#include "config.h"
#include "types.h"

#define PROJECT_IPC_KEY_BASE 0x433000
#define IPC_SHM_KEY (PROJECT_IPC_KEY_BASE + 1)
#define IPC_SEM_KEY (PROJECT_IPC_KEY_BASE + 2)
#define IPC_MSG_KEY (PROJECT_IPC_KEY_BASE + 3)

#define MSG_CONTROL 1L
#define MSG_LIGHT_N 10L
#define MSG_LIGHT_S 11L
#define MSG_LIGHT_E 12L
#define MSG_LIGHT_W 13L
#define MSG_LIGHT_ACK 20L
#define MSG_LOG 30L

typedef enum {
    SEM_LIGHTS = 0,
    SEM_PHASE = 1,
    SEM_DEMAND = 2,
    SEM_PEDESTRIAN = 3,
    SEM_EMERGENCY = 4,
    SEM_COUNTDOWN = 5,
    SEM_SYSTEM = 6,
    SEM_COUNT = 7
} semaphore_index_t;

typedef enum {
    LOG_DEBUG = 0,
    LOG_INFO = 1,
    LOG_WARN = 2,
    LOG_ERROR = 3,
    LOG_TIMING_VIOLATION = 4,
    LOG_SAFETY_VIOLATION = 5
} log_level_t;

typedef struct {
    int shmid;
    int semid;
    int msgid;
    system_state_t *state;
} ipc_handles_t;

long message_type_for_light(direction_t dir);
const char *log_level_name(int level);
long long monotonic_ms(void);
void sleep_ms(int millis);
int ipc_create(ipc_handles_t *ipc);
int ipc_attach_existing(ipc_handles_t *ipc);
void ipc_detach(ipc_handles_t *ipc);
void ipc_destroy(const ipc_handles_t *ipc);
int ipc_lock(int semid, semaphore_index_t sem);
int ipc_unlock(int semid, semaphore_index_t sem);
int ipc_lock_all(int semid);
int ipc_unlock_all(int semid);
int ipc_send(int msgid, const ipc_message_t *msg);
int ipc_recv_nowait(int msgid, long mtype, ipc_message_t *msg);
int ipc_recv_blocking(int msgid, long mtype, ipc_message_t *msg);
void init_system_state(system_state_t *state);
int state_shutdown_requested(ipc_handles_t *ipc);
void state_request_shutdown(ipc_handles_t *ipc);
int state_snapshot(ipc_handles_t *ipc, system_state_t *snapshot);
int publish_vehicle_arrival(ipc_handles_t *ipc, direction_t dir);
int publish_vehicle_arrival_for_movement(ipc_handles_t *ipc, direction_t dir, movement_t movement);
int publish_vehicle_departure(ipc_handles_t *ipc, direction_t dir);
int publish_vehicle_departure_for_movement(ipc_handles_t *ipc, direction_t dir, movement_t movement);
int publish_pedestrian_request(ipc_handles_t *ipc, direction_t dir);
int publish_emergency_request(ipc_handles_t *ipc, direction_t dir);
void send_logf(int msgid, log_level_t level, const char *source, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));
void send_control_event(int msgid, event_kind_t kind, direction_t dir, const char *source);
void send_vehicle_event(int msgid, direction_t dir, movement_t movement, const char *source);
void set_process_name(const char *name);

int run_intersection_control(ipc_handles_t *ipc, const config_t *cfg);
int run_traffic_light(ipc_handles_t *ipc, const config_t *cfg, direction_t dir);
int run_vehicle_detector(ipc_handles_t *ipc, const config_t *cfg);
int run_pedestrian_handler(ipc_handles_t *ipc, const config_t *cfg);
int run_emergency_handler(ipc_handles_t *ipc, const config_t *cfg);
int run_logger(ipc_handles_t *ipc, const config_t *cfg);
int run_visualizer(ipc_handles_t *ipc, const config_t *cfg);

#endif
