#include "ipc_common.h"

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ipc.h>
#include <sys/msg.h>
#include <sys/prctl.h>
#include <sys/sem.h>
#include <sys/shm.h>
#include <time.h>
#include <unistd.h>

union semun {
    int val;
    struct semid_ds *buf;
    unsigned short *array;
};

/**
 * Return a stable long message type for one traffic-light process.
 */
long message_type_for_light(direction_t dir)
{
    switch (dir) {
    case DIR_NORTH:
        return MSG_LIGHT_N;
    case DIR_SOUTH:
        return MSG_LIGHT_S;
    case DIR_EAST:
        return MSG_LIGHT_E;
    case DIR_WEST:
        return MSG_LIGHT_W;
    default:
        return MSG_LIGHT_N;
    }
}

/**
 * Convert a direction enum to a display name.
 */
const char *direction_name(direction_t dir)
{
    switch (dir) {
    case DIR_NORTH:
        return "North";
    case DIR_SOUTH:
        return "South";
    case DIR_EAST:
        return "East";
    case DIR_WEST:
        return "West";
    default:
        return "Unknown";
    }
}

/**
 * Convert a direction enum to a one-letter display name.
 */
const char *direction_short_name(direction_t dir)
{
    switch (dir) {
    case DIR_NORTH:
        return "N";
    case DIR_SOUTH:
        return "S";
    case DIR_EAST:
        return "E";
    case DIR_WEST:
        return "W";
    default:
        return "?";
    }
}

/**
 * Convert a light enum to a display name.
 */
const char *light_state_name(light_state_t state)
{
    switch (state) {
    case LIGHT_RED:
        return "RED";
    case LIGHT_YELLOW:
        return "YELLOW";
    case LIGHT_GREEN:
        return "GREEN";
    default:
        return "UNKNOWN";
    }
}

/**
 * Convert a phase enum to a display name.
 */
const char *phase_name(phase_t phase)
{
    switch (phase) {
    case PHASE_ALL_RED:
        return "ALL_RED";
    case PHASE_NS_STRAIGHT_GREEN:
        return "N/S_STRAIGHT_GREEN";
    case PHASE_NS_LEFT_GREEN:
        return "N/S_LEFT_GREEN";
    case PHASE_NS_YELLOW:
        return "N/S_YELLOW";
    case PHASE_EW_STRAIGHT_GREEN:
        return "E/W_STRAIGHT_GREEN";
    case PHASE_EW_LEFT_GREEN:
        return "E/W_LEFT_GREEN";
    case PHASE_EW_YELLOW:
        return "E/W_YELLOW";
    case PHASE_EMERGENCY_GREEN:
        return "EMERGENCY_GREEN";
    case PHASE_SHUTDOWN:
        return "SHUTDOWN";
    default:
        return "UNKNOWN";
    }
}

/**
 * Convert a movement enum to a display name.
 */
const char *movement_name(movement_t movement)
{
    switch (movement) {
    case MOV_STRAIGHT_RIGHT:
        return "straight/right";
    case MOV_LEFT:
        return "left turn";
    default:
        return "unknown movement";
    }
}

/**
 * Convert a movement enum to a compact display label.
 */
const char *movement_short_name(movement_t movement)
{
    switch (movement) {
    case MOV_STRAIGHT_RIGHT:
        return "S/R";
    case MOV_LEFT:
        return "L";
    default:
        return "?";
    }
}

/**
 * Convert a log level enum to a display name.
 */
const char *log_level_name(int level)
{
    switch (level) {
    case LOG_DEBUG:
        return "DEBUG";
    case LOG_INFO:
        return "INFO";
    case LOG_WARN:
        return "WARN";
    case LOG_ERROR:
        return "ERROR";
    case LOG_TIMING_VIOLATION:
        return "TIMING_VIOLATION";
    case LOG_SAFETY_VIOLATION:
        return "SAFETY_VIOLATION";
    default:
        return "INFO";
    }
}

/**
 * Parse keyboard direction commands.
 */
int direction_from_key(int key, direction_t *dir)
{
    switch (key) {
    case 'n':
    case 'N':
    case '1':
        *dir = DIR_NORTH;
        return 0;
    case 's':
    case 'S':
    case '2':
        *dir = DIR_SOUTH;
        return 0;
    case 'e':
    case 'E':
    case '3':
        *dir = DIR_EAST;
        return 0;
    case 'w':
    case 'W':
    case '4':
        *dir = DIR_WEST;
        return 0;
    default:
        return -1;
    }
}

/**
 * Return zero for the north/south pair and one for the east/west pair.
 */
int pair_for_direction(direction_t dir)
{
    return (dir == DIR_NORTH || dir == DIR_SOUTH) ? 0 : 1;
}

/**
 * Return monotonic time in milliseconds for real-time interval checks.
 */
long long monotonic_ms(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (long long)ts.tv_sec * 1000LL + (long long)(ts.tv_nsec / 1000000L);
}

/**
 * Sleep for the requested number of milliseconds, retrying after signals.
 */
void sleep_ms(int millis)
{
    struct timespec req;
    struct timespec rem;

    if (millis <= 0) {
        return;
    }
    req.tv_sec = millis / 1000;
    req.tv_nsec = (long)(millis % 1000) * 1000000L;
    while (nanosleep(&req, &rem) != 0 && errno == EINTR) {
        req = rem;
    }
}

/**
 * Initialize the shared state to a safe all-red baseline.
 */
void init_system_state(system_state_t *state)
{
    int i;

    memset(state, 0, sizeof(*state));
    for (i = 0; i < DIR_COUNT; i++) {
        state->lights[i] = LIGHT_RED;
        state->left_lights[i] = LIGHT_RED;
    }
    state->active_phase = PHASE_ALL_RED;
    state->emergency_dir = DIR_NORTH;
    state->phase_start_ms = monotonic_ms();
    state->phase_end_ms = state->phase_start_ms;
}

/**
 * Create all SysV IPC resources used by the system.
 */
int ipc_create(ipc_handles_t *ipc)
{
    union semun arg;
    unsigned short values[SEM_COUNT];
    int i;

    memset(ipc, 0, sizeof(*ipc));
    ipc->shmid = shmget(IPC_SHM_KEY, sizeof(system_state_t), IPC_CREAT | IPC_EXCL | 0660);
    if (ipc->shmid < 0 && errno == EEXIST) {
        ipc->shmid = shmget(IPC_SHM_KEY, sizeof(system_state_t), 0660);
        if (ipc->shmid >= 0) {
            shmctl(ipc->shmid, IPC_RMID, NULL);
        }
        ipc->shmid = shmget(IPC_SHM_KEY, sizeof(system_state_t), IPC_CREAT | IPC_EXCL | 0660);
    }
    if (ipc->shmid < 0) {
        perror("shmget");
        return -1;
    }
    ipc->state = (system_state_t *)shmat(ipc->shmid, NULL, 0);
    if (ipc->state == (void *)-1) {
        perror("shmat");
        ipc->state = NULL;
        return -1;
    }

    ipc->semid = semget(IPC_SEM_KEY, SEM_COUNT, IPC_CREAT | IPC_EXCL | 0660);
    if (ipc->semid < 0 && errno == EEXIST) {
        ipc->semid = semget(IPC_SEM_KEY, SEM_COUNT, 0660);
        if (ipc->semid >= 0) {
            semctl(ipc->semid, 0, IPC_RMID);
        }
        ipc->semid = semget(IPC_SEM_KEY, SEM_COUNT, IPC_CREAT | IPC_EXCL | 0660);
    }
    if (ipc->semid < 0) {
        perror("semget");
        return -1;
    }
    for (i = 0; i < SEM_COUNT; i++) {
        values[i] = 1;
    }
    arg.array = values;
    if (semctl(ipc->semid, 0, SETALL, arg) != 0) {
        perror("semctl SETALL");
        return -1;
    }

    ipc->msgid = msgget(IPC_MSG_KEY, IPC_CREAT | IPC_EXCL | 0660);
    if (ipc->msgid < 0 && errno == EEXIST) {
        ipc->msgid = msgget(IPC_MSG_KEY, 0660);
        if (ipc->msgid >= 0) {
            msgctl(ipc->msgid, IPC_RMID, NULL);
        }
        ipc->msgid = msgget(IPC_MSG_KEY, IPC_CREAT | IPC_EXCL | 0660);
    }
    if (ipc->msgid < 0) {
        perror("msgget");
        return -1;
    }
    init_system_state(ipc->state);
    return 0;
}

/**
 * Attach to already-created SysV IPC resources.
 */
int ipc_attach_existing(ipc_handles_t *ipc)
{
    memset(ipc, 0, sizeof(*ipc));
    ipc->shmid = shmget(IPC_SHM_KEY, sizeof(system_state_t), 0660);
    ipc->semid = semget(IPC_SEM_KEY, SEM_COUNT, 0660);
    ipc->msgid = msgget(IPC_MSG_KEY, 0660);
    if (ipc->shmid < 0 || ipc->semid < 0 || ipc->msgid < 0) {
        return -1;
    }
    ipc->state = (system_state_t *)shmat(ipc->shmid, NULL, 0);
    if (ipc->state == (void *)-1) {
        ipc->state = NULL;
        return -1;
    }
    return 0;
}

/**
 * Detach the current process from shared memory.
 */
void ipc_detach(ipc_handles_t *ipc)
{
    if (ipc != NULL && ipc->state != NULL) {
        shmdt(ipc->state);
        ipc->state = NULL;
    }
}

/**
 * Remove all IPC resources. Only the parent controller calls this.
 */
void ipc_destroy(const ipc_handles_t *ipc)
{
    if (ipc == NULL) {
        return;
    }
    if (ipc->shmid >= 0) {
        shmctl(ipc->shmid, IPC_RMID, NULL);
    }
    if (ipc->semid >= 0) {
        semctl(ipc->semid, 0, IPC_RMID);
    }
    if (ipc->msgid >= 0) {
        msgctl(ipc->msgid, IPC_RMID, NULL);
    }
}

/**
 * Lock one SysV semaphore, retrying after signal interruption.
 */
int ipc_lock(int semid, semaphore_index_t sem)
{
    struct sembuf op;

    op.sem_num = (unsigned short)sem;
    op.sem_op = -1;
    op.sem_flg = SEM_UNDO;
    while (semop(semid, &op, 1) != 0) {
        if (errno != EINTR) {
            return -1;
        }
    }
    return 0;
}

/**
 * Unlock one SysV semaphore.
 */
int ipc_unlock(int semid, semaphore_index_t sem)
{
    struct sembuf op;

    op.sem_num = (unsigned short)sem;
    op.sem_op = 1;
    op.sem_flg = SEM_UNDO;
    return semop(semid, &op, 1);
}

/**
 * Lock every shared-state semaphore in ascending order to avoid deadlock.
 */
int ipc_lock_all(int semid)
{
    int i;

    for (i = 0; i < SEM_COUNT; i++) {
        if (ipc_lock(semid, (semaphore_index_t)i) != 0) {
            while (--i >= 0) {
                ipc_unlock(semid, (semaphore_index_t)i);
            }
            return -1;
        }
    }
    return 0;
}

/**
 * Unlock every shared-state semaphore in reverse order.
 */
int ipc_unlock_all(int semid)
{
    int i;
    int rc = 0;

    for (i = SEM_COUNT - 1; i >= 0; i--) {
        if (ipc_unlock(semid, (semaphore_index_t)i) != 0) {
            rc = -1;
        }
    }
    return rc;
}

/**
 * Send one SysV message.
 */
int ipc_send(int msgid, const ipc_message_t *msg)
{
    size_t sz = sizeof(*msg) - sizeof(long);

    while (msgsnd(msgid, msg, sz, 0) != 0) {
        if (errno != EINTR) {
            return -1;
        }
    }
    return 0;
}

/**
 * Receive one message without blocking.
 */
int ipc_recv_nowait(int msgid, long mtype, ipc_message_t *msg)
{
    ssize_t rc;

    rc = msgrcv(msgid, msg, sizeof(*msg) - sizeof(long), mtype, IPC_NOWAIT);
    if (rc < 0) {
        return -1;
    }
    return 0;
}

/**
 * Receive one message and block until it arrives or a non-retryable error occurs.
 */
int ipc_recv_blocking(int msgid, long mtype, ipc_message_t *msg)
{
    ssize_t rc;

    do {
        rc = msgrcv(msgid, msg, sizeof(*msg) - sizeof(long), mtype, 0);
    } while (rc < 0 && errno == EINTR);
    return rc < 0 ? -1 : 0;
}

/**
 * Return whether a graceful shutdown has been requested.
 */
int state_shutdown_requested(ipc_handles_t *ipc)
{
    int requested = 1;

    if (ipc == NULL || ipc->state == NULL || ipc_lock(ipc->semid, SEM_SYSTEM) != 0) {
        return 1;
    }
    requested = ipc->state->shutdown_requested != 0;
    ipc_unlock(ipc->semid, SEM_SYSTEM);
    return requested;
}

/**
 * Set the shared shutdown flag.
 */
void state_request_shutdown(ipc_handles_t *ipc)
{
    if (ipc == NULL || ipc->state == NULL || ipc_lock(ipc->semid, SEM_SYSTEM) != 0) {
        return;
    }
    ipc->state->shutdown_requested = 1;
    ipc_unlock(ipc->semid, SEM_SYSTEM);
}

/**
 * Copy a consistent shared-state snapshot for read-only consumers.
 */
int state_snapshot(ipc_handles_t *ipc, system_state_t *snapshot)
{
    if (ipc_lock_all(ipc->semid) != 0) {
        return -1;
    }
    *snapshot = *ipc->state;
    ipc_unlock_all(ipc->semid);
    return 0;
}

/**
 * Publish a vehicle arrival to the shared visual/controller queue.
 */
int publish_vehicle_arrival(ipc_handles_t *ipc, direction_t dir)
{
    return publish_vehicle_arrival_for_movement(ipc, dir, MOV_STRAIGHT_RIGHT);
}

/**
 * Publish a movement-specific vehicle arrival to shared memory.
 */
int publish_vehicle_arrival_for_movement(ipc_handles_t *ipc, direction_t dir, movement_t movement)
{
    if (ipc_lock(ipc->semid, SEM_DEMAND) != 0) {
        return -1;
    }
    if (movement == MOV_LEFT) {
        ipc->state->pending_left_vehicles[dir]++;
    } else {
        ipc->state->pending_vehicles[dir]++;
    }
    ipc->state->transition_seq++;
    ipc_unlock(ipc->semid, SEM_DEMAND);
    return 0;
}

/**
 * Remove one queued vehicle after it has departed on green.
 */
int publish_vehicle_departure(ipc_handles_t *ipc, direction_t dir)
{
    return publish_vehicle_departure_for_movement(ipc, dir, MOV_STRAIGHT_RIGHT);
}

/**
 * Remove one queued movement-specific vehicle after it has departed on green.
 */
int publish_vehicle_departure_for_movement(ipc_handles_t *ipc, direction_t dir, movement_t movement)
{
    int departed = 0;

    if (ipc_lock(ipc->semid, SEM_DEMAND) != 0) {
        return -1;
    }
    if (movement == MOV_LEFT && ipc->state->pending_left_vehicles[dir] > 0) {
        ipc->state->pending_left_vehicles[dir]--;
        ipc->state->transition_seq++;
        departed = 1;
    } else if (movement == MOV_STRAIGHT_RIGHT && ipc->state->pending_vehicles[dir] > 0) {
        ipc->state->pending_vehicles[dir]--;
        ipc->state->transition_seq++;
        departed = 1;
    }
    ipc_unlock(ipc->semid, SEM_DEMAND);
    return departed;
}

/**
 * Publish a pedestrian button press to shared memory.
 */
int publish_pedestrian_request(ipc_handles_t *ipc, direction_t dir)
{
    long long now = monotonic_ms();

    if (ipc_lock(ipc->semid, SEM_PEDESTRIAN) != 0) {
        return -1;
    }
    if (!ipc->state->pending_pedestrians[dir] && !ipc->state->walk_active[dir]) {
        ipc->state->pedestrian_request_ms[dir] = now;
    }
    ipc->state->pending_pedestrians[dir] = 1;
    ipc->state->transition_seq++;
    ipc_unlock(ipc->semid, SEM_PEDESTRIAN);
    return 0;
}

/**
 * Publish an emergency vehicle detection to shared memory.
 */
int publish_emergency_request(ipc_handles_t *ipc, direction_t dir)
{
    long long now = monotonic_ms();

    if (ipc_lock(ipc->semid, SEM_EMERGENCY) != 0) {
        return -1;
    }
    if (!ipc->state->emergency_pending[dir]) {
        ipc->state->emergency_request_ms[dir] = now;
    }
    ipc->state->emergency_pending[dir] = 1;
    ipc->state->transition_seq++;
    ipc_unlock(ipc->semid, SEM_EMERGENCY);
    return 0;
}

/**
 * Send a formatted log message to the logger process.
 */
void send_logf(int msgid, log_level_t level, const char *source, const char *fmt, ...)
{
    ipc_message_t msg;
    va_list ap;

    memset(&msg, 0, sizeof(msg));
    msg.mtype = MSG_LOG;
    msg.kind = EVENT_LOG;
    msg.level = level;
    msg.sender_pid = getpid();
    msg.created_ms = monotonic_ms();
    snprintf(msg.source, sizeof(msg.source), "%s", source);
    va_start(ap, fmt);
    vsnprintf(msg.text, sizeof(msg.text), fmt, ap);
    va_end(ap);
    if (ipc_send(msgid, &msg) != 0) {
        fprintf(stderr, "[%s] %s\n", source, msg.text);
    }
}

/**
 * Send a direction-oriented event to the intersection controller.
 */
void send_control_event(int msgid, event_kind_t kind, direction_t dir, const char *source)
{
    ipc_message_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.mtype = MSG_CONTROL;
    msg.kind = kind;
    msg.direction = (int)dir;
    msg.movement = (int)MOV_STRAIGHT_RIGHT;
    msg.sender_pid = getpid();
    msg.created_ms = monotonic_ms();
    snprintf(msg.source, sizeof(msg.source), "%s", source);
    snprintf(msg.text, sizeof(msg.text), "%s event for %s", source, direction_name(dir));
    ipc_send(msgid, &msg);
}

/**
 * Send a movement-specific vehicle event to the intersection controller.
 */
void send_vehicle_event(int msgid, direction_t dir, movement_t movement, const char *source)
{
    ipc_message_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.mtype = MSG_CONTROL;
    msg.kind = EVENT_VEHICLE;
    msg.direction = (int)dir;
    msg.movement = (int)movement;
    msg.sender_pid = getpid();
    msg.created_ms = monotonic_ms();
    snprintf(msg.source, sizeof(msg.source), "%s", source);
    snprintf(msg.text, sizeof(msg.text), "%s %s event for %s",
             source, movement_name(movement), direction_name(dir));
    ipc_send(msgid, &msg);
}

/**
 * Set the Linux process name used by ps/top where supported.
 */
void set_process_name(const char *name)
{
#ifdef PR_SET_NAME
    prctl(PR_SET_NAME, (unsigned long)name, 0UL, 0UL, 0UL);
#else
    (void)name;
#endif
}
