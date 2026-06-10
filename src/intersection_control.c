#include "ipc_common.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t controller_stop = 0;

typedef struct {
    ipc_handles_t *ipc;
    const config_t *cfg;
    int current_pair;
    movement_t current_movement;
    long long green_start_ms;
    long long yellow_since_ms[DIR_COUNT];
    long long pedestrian_request_ms[DIR_COUNT];
    long long pedestrian_walk_end_ms[DIR_COUNT];
    long long emergency_request_ms[DIR_COUNT];
    long long last_vehicle_departure_ms[DIR_COUNT][MOV_COUNT];
    int pedestrian_wait_logged[DIR_COUNT];
    light_state_t known_lights[DIR_COUNT][MOV_COUNT];
    long long last_all_red_start_ms;
    int have_all_red_interval;
} control_ctx_t;

/**
 * Mark the intersection controller for shutdown.
 */
static void controller_signal_handler(int signo)
{
    (void)signo;
    controller_stop = 1;
}

/**
 * Install signal handlers for the intersection controller.
 */
static void install_controller_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = controller_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Return a bit mask for all directions in a vehicle pair.
 */
static int pair_mask(int pair)
{
    if (pair == 0) {
        return (1 << DIR_NORTH) | (1 << DIR_SOUTH);
    }
    return (1 << DIR_EAST) | (1 << DIR_WEST);
}

/**
 * Return the opposite vehicle pair.
 */
static int opposite_pair(int pair)
{
    return pair == 0 ? 1 : 0;
}

/**
 * Return true when the direction belongs to a pair.
 */
static int direction_in_pair(direction_t dir, int pair)
{
    return (pair_mask(pair) & (1 << dir)) != 0;
}

/**
 * Return the phase enum for a protected green movement.
 */
static phase_t green_phase_for(int pair, movement_t movement)
{
    if (pair == 0) {
        return movement == MOV_LEFT ? PHASE_NS_LEFT_GREEN : PHASE_NS_STRAIGHT_GREEN;
    }
    return movement == MOV_LEFT ? PHASE_EW_LEFT_GREEN : PHASE_EW_STRAIGHT_GREEN;
}

/**
 * Return the yellow phase enum for an axis.
 */
static phase_t yellow_phase_for(int pair)
{
    return pair == 0 ? PHASE_NS_YELLOW : PHASE_EW_YELLOW;
}

/**
 * Set the active phase and countdown fields atomically.
 */
static void publish_phase(control_ctx_t *ctx, phase_t phase, int duration_sec)
{
    long long now = monotonic_ms();
    long long end = now + (long long)duration_sec * 1000LL;

    if (ipc_lock_all(ctx->ipc->semid) != 0) {
        return;
    }
    ctx->ipc->state->active_phase = phase;
    ctx->ipc->state->phase_start_ms = now;
    ctx->ipc->state->phase_end_ms = end;
    ctx->ipc->state->countdown_sec = duration_sec;
    ctx->ipc->state->transition_seq++;
    ipc_unlock_all(ctx->ipc->semid);
}

/**
 * Update only the countdown for a currently active phase.
 */
static void update_countdown(control_ctx_t *ctx, long long end_ms)
{
    long long now = monotonic_ms();
    long long remaining = end_ms > now ? end_ms - now : 0;
    int sec = (int)((remaining + 999LL) / 1000LL);

    if (ipc_lock(ctx->ipc->semid, SEM_COUNTDOWN) != 0) {
        return;
    }
    ctx->ipc->state->countdown_sec = sec;
    ctx->ipc->state->phase_end_ms = end_ms;
    ipc_unlock(ctx->ipc->semid, SEM_COUNTDOWN);
}

/**
 * Set emergency mode fields under their own semaphore.
 */
static void set_emergency_active(control_ctx_t *ctx, int active, direction_t dir, int duration_sec)
{
    long long now = monotonic_ms();

    if (ipc_lock(ctx->ipc->semid, SEM_EMERGENCY) != 0) {
        return;
    }
    ctx->ipc->state->emergency_active = active;
    ctx->ipc->state->emergency_dir = dir;
    if (active) {
        ctx->ipc->state->emergency_active_start_ms = now;
        ctx->ipc->state->emergency_active_end_ms = now + (long long)duration_sec * 1000LL;
    } else {
        ctx->ipc->state->emergency_active_start_ms = 0;
        ctx->ipc->state->emergency_active_end_ms = 0;
    }
    ctx->ipc->state->transition_seq++;
    ipc_unlock(ctx->ipc->semid, SEM_EMERGENCY);
}

/**
 * Log a safety violation and force a shared shutdown.
 */
static void safety_violation(control_ctx_t *ctx, const char *where, const char *detail)
{
    send_logf(ctx->ipc->msgid, LOG_SAFETY_VIOLATION, "intersection_control",
              "%s: %s", where, detail);
    state_request_shutdown(ctx->ipc);
    controller_stop = 1;
}

/**
 * Assert intersection invariants against a consistent state snapshot.
 */
static int safety_monitor(control_ctx_t *ctx, const char *where)
{
    system_state_t s;
    int ns_green;
    int ew_green;
    int d;

    if (state_snapshot(ctx->ipc, &s) != 0) {
        safety_violation(ctx, where, "could not read shared state");
        return -1;
    }
    ns_green = s.lights[DIR_NORTH] == LIGHT_GREEN || s.lights[DIR_SOUTH] == LIGHT_GREEN ||
               s.left_lights[DIR_NORTH] == LIGHT_GREEN || s.left_lights[DIR_SOUTH] == LIGHT_GREEN;
    ew_green = s.lights[DIR_EAST] == LIGHT_GREEN || s.lights[DIR_WEST] == LIGHT_GREEN ||
               s.left_lights[DIR_EAST] == LIGHT_GREEN || s.left_lights[DIR_WEST] == LIGHT_GREEN;
    if (ns_green && ew_green) {
        safety_violation(ctx, where, "N/S and E/W green at the same time");
        return -1;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        if (s.lights[d] == LIGHT_GREEN && s.left_lights[d] == LIGHT_GREEN) {
            safety_violation(ctx, where, "straight/right and left-turn lights green together for one direction");
            return -1;
        }
        if (s.walk_active[d] && (s.lights[d] != LIGHT_RED || s.left_lights[d] != LIGHT_RED)) {
            safety_violation(ctx, where, "pedestrian WALK while a matching vehicle movement is not red");
            return -1;
        }
    }
    if (s.emergency_active) {
        int emergency_pair = pair_for_direction(s.emergency_dir);
        if (emergency_pair == 0 && ew_green) {
            safety_violation(ctx, where, "E/W green conflicts with N/S emergency");
            return -1;
        }
        if (emergency_pair == 1 && ns_green) {
            safety_violation(ctx, where, "N/S green conflicts with E/W emergency");
            return -1;
        }
    }
    return 0;
}

/**
 * Remember one acknowledged light transition and check yellow timing.
 */
static int note_ack_transition(control_ctx_t *ctx, direction_t dir,
                               movement_t movement, light_state_t next)
{
    light_state_t prev = ctx->known_lights[dir][movement];
    long long now = monotonic_ms();
    long long yellow_required = (long long)ctx->cfg->yellow_duration * 1000LL;

    if (prev == LIGHT_GREEN && next == LIGHT_RED) {
        safety_violation(ctx, "light_ack", "direct GREEN->RED transition observed");
        return -1;
    }
    if (prev == LIGHT_GREEN && next == LIGHT_YELLOW) {
        ctx->yellow_since_ms[dir] = now;
    }
    if (prev == LIGHT_YELLOW && next == LIGHT_RED) {
        if (now - ctx->yellow_since_ms[dir] < yellow_required) {
            safety_violation(ctx, "light_ack", "yellow interval shorter than configured duration");
            return -1;
        }
    }
    ctx->known_lights[dir][movement] = next;
    return 0;
}

/**
 * Send a command to one traffic-light process.
 */
static int send_light_command(control_ctx_t *ctx, direction_t dir,
                              movement_t movement, light_state_t state)
{
    ipc_message_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.mtype = message_type_for_light(dir);
    msg.kind = EVENT_LIGHT_COMMAND;
    msg.direction = (int)dir;
    msg.movement = (int)movement;
    msg.value = (int)state;
    msg.sender_pid = getpid();
    msg.created_ms = monotonic_ms();
    snprintf(msg.source, sizeof(msg.source), "intersection_control");
    snprintf(msg.text, sizeof(msg.text), "set %s %s to %s",
             direction_name(dir), movement_name(movement), light_state_name(state));
    if (ipc_send(ctx->ipc->msgid, &msg) != 0) {
        send_logf(ctx->ipc->msgid, LOG_ERROR, "intersection_control",
                  "failed to send %s command to %s: %s",
                  movement_name(movement), direction_name(dir), strerror(errno));
        return -1;
    }
    return 0;
}

/**
 * Drain all pending controller events into shared demand flags.
 */
static void drain_control_events(control_ctx_t *ctx)
{
    ipc_message_t msg;

    while (ipc_recv_nowait(ctx->ipc->msgid, MSG_CONTROL, &msg) == 0) {
        direction_t dir = (direction_t)msg.direction;
        long long created = msg.created_ms != 0 ? msg.created_ms : monotonic_ms();

        if (msg.kind == EVENT_VEHICLE) {
            movement_t movement = msg.movement == (int)MOV_LEFT ? MOV_LEFT : MOV_STRAIGHT_RIGHT;

            send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
                      "%s vehicle demand observed from %s",
                      movement_name(movement), direction_name(dir));
        } else if (msg.kind == EVENT_PEDESTRIAN) {
            ipc_lock(ctx->ipc->semid, SEM_PEDESTRIAN);
            if (ctx->pedestrian_request_ms[dir] == 0) {
                ctx->pedestrian_request_ms[dir] = created;
                ctx->pedestrian_wait_logged[dir] = 0;
            }
            if (!ctx->ipc->state->pending_pedestrians[dir] && !ctx->ipc->state->walk_active[dir]) {
                ctx->ipc->state->pending_pedestrians[dir] = 1;
                ctx->ipc->state->pedestrian_request_ms[dir] = created;
            }
            ipc_unlock(ctx->ipc->semid, SEM_PEDESTRIAN);
            send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
                      "pedestrian request pending for %s", direction_name(dir));
        } else if (msg.kind == EVENT_EMERGENCY) {
            ipc_lock(ctx->ipc->semid, SEM_EMERGENCY);
            if (ctx->emergency_request_ms[dir] == 0) {
                ctx->emergency_request_ms[dir] = created;
            }
            if (!ctx->ipc->state->emergency_pending[dir]) {
                ctx->ipc->state->emergency_pending[dir] = 1;
                ctx->ipc->state->emergency_request_ms[dir] = created;
            }
            ipc_unlock(ctx->ipc->semid, SEM_EMERGENCY);
            send_logf(ctx->ipc->msgid, LOG_WARN, "intersection_control",
                      "emergency request pending for %s", direction_name(dir));
        } else if (msg.kind == EVENT_SHUTDOWN) {
            controller_stop = 1;
        }
    }
}

/**
 * Wait for a set of traffic lights to acknowledge the expected state.
 */
static int wait_for_acks(control_ctx_t *ctx, int mask, movement_t movement, light_state_t state)
{
    int seen = 0;
    long long deadline = monotonic_ms() + (long long)ctx->cfg->light_ack_timeout_ms;

    while ((seen & mask) != mask && !controller_stop && !state_shutdown_requested(ctx->ipc)) {
        ipc_message_t ack;

        drain_control_events(ctx);
        if (ipc_recv_nowait(ctx->ipc->msgid, MSG_LIGHT_ACK, &ack) == 0) {
            direction_t dir = (direction_t)ack.direction;
            movement_t ack_movement = ack.movement == (int)MOV_LEFT ? MOV_LEFT : MOV_STRAIGHT_RIGHT;

            if ((mask & (1 << dir)) && ack_movement == movement && ack.value == (int)state) {
                if (note_ack_transition(ctx, dir, movement, state) != 0) {
                    return -1;
                }
                seen |= (1 << dir);
                safety_monitor(ctx, "acknowledged_light_transition");
            }
        } else if (errno != ENOMSG && errno != EINTR) {
            send_logf(ctx->ipc->msgid, LOG_ERROR, "intersection_control",
                      "ack receive failed: %s", strerror(errno));
            return -1;
        }
        if (monotonic_ms() > deadline) {
            send_logf(ctx->ipc->msgid, LOG_TIMING_VIOLATION, "intersection_control",
                      "%s light ack deadline missed for state %s",
                      movement_name(movement), light_state_name(state));
            return -1;
        }
        sleep_ms(ctx->cfg->control_tick_ms);
    }
    return (seen & mask) == mask ? 0 : -1;
}

/**
 * Command every light in a mask to one state and wait for acknowledgements.
 */
static int command_mask(control_ctx_t *ctx, int mask, movement_t movement, light_state_t state)
{
    int d;

    for (d = 0; d < DIR_COUNT; d++) {
        if ((mask & (1 << d)) &&
            send_light_command(ctx, (direction_t)d, movement, state) != 0) {
            return -1;
        }
    }
    return wait_for_acks(ctx, mask, movement, state);
}

/**
 * Remove one queued vehicle per configured interval while its light is green.
 */
static void simulate_vehicle_departures(control_ctx_t *ctx)
{
    long long now = monotonic_ms();
    int departed[DIR_COUNT][MOV_COUNT] = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } };
    int d;

    for (d = 0; d < DIR_COUNT; d++) {
        int m;

        for (m = 0; m < MOV_COUNT; m++) {
            if (ctx->known_lights[d][m] != LIGHT_GREEN) {
                ctx->last_vehicle_departure_ms[d][m] = now;
                continue;
            }
            if (ctx->last_vehicle_departure_ms[d][m] == 0) {
                ctx->last_vehicle_departure_ms[d][m] = now;
            }
            if (now - ctx->last_vehicle_departure_ms[d][m] >=
                (long long)ctx->cfg->vehicle_departure_interval_ms) {
                int rc = publish_vehicle_departure_for_movement(ctx->ipc, (direction_t)d, (movement_t)m);

                if (rc > 0) {
                    departed[d][m] = 1;
                    ctx->last_vehicle_departure_ms[d][m] = now;
                }
            }
        }
    }
    for (d = 0; d < DIR_COUNT; d++) {
        int m;

        for (m = 0; m < MOV_COUNT; m++) {
            if (departed[d][m]) {
                send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
                          "one %s %s vehicle departed on green",
                          direction_name((direction_t)d), movement_name((movement_t)m));
            }
        }
    }
}

/**
 * Sleep through a timed phase while still draining event messages.
 */
static void phase_wait(control_ctx_t *ctx, int duration_sec)
{
    long long end_ms = monotonic_ms() + (long long)duration_sec * 1000LL;

    while (!controller_stop && !state_shutdown_requested(ctx->ipc) && monotonic_ms() < end_ms) {
        drain_control_events(ctx);
        simulate_vehicle_departures(ctx);
        update_countdown(ctx, end_ms);
        sleep_ms(ctx->cfg->control_tick_ms);
    }
    update_countdown(ctx, monotonic_ms());
}

/**
 * Clear pedestrian WALK signals that would conflict with a target vehicle pair.
 */
static void clear_walks_for_pair(control_ctx_t *ctx, int pair, const char *reason)
{
    int d;

    if (ipc_lock(ctx->ipc->semid, SEM_PEDESTRIAN) != 0) {
        return;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        if (direction_in_pair((direction_t)d, pair) && ctx->ipc->state->walk_active[d]) {
            ctx->ipc->state->walk_active[d] = 0;
            ctx->ipc->state->pedestrian_walk_start_ms[d] = 0;
            ctx->ipc->state->pedestrian_walk_end_ms[d] = 0;
            ctx->pedestrian_walk_end_ms[d] = 0;
            send_logf(ctx->ipc->msgid, LOG_WARN, "intersection_control",
                      "pedestrian WALK for %s cleared: %s", direction_name((direction_t)d), reason);
        }
    }
    ctx->ipc->state->transition_seq++;
    ipc_unlock(ctx->ipc->semid, SEM_PEDESTRIAN);
}

/**
 * Enter a green phase after checking the all-red interval requirement.
 */
static int enter_green_pair(control_ctx_t *ctx, int pair, movement_t movement,
                            int emergency, direction_t emergency_dir)
{
    long long now = monotonic_ms();
    long long required = (long long)ctx->cfg->all_red_duration * 1000LL;
    phase_t phase = green_phase_for(pair, movement);

    if (ctx->have_all_red_interval && now - ctx->last_all_red_start_ms < required) {
        safety_violation(ctx, "enter_green_pair", "all-red interval shorter than configured duration");
        return -1;
    }
    clear_walks_for_pair(ctx, pair, emergency ? "emergency preemption" : "vehicle phase change");
    ctx->current_movement = movement;
    if (command_mask(ctx, pair_mask(pair), movement, LIGHT_GREEN) != 0) {
        return -1;
    }
    ctx->current_pair = pair;
    ctx->green_start_ms = monotonic_ms();
    for (int d = 0; d < DIR_COUNT; d++) {
        if (direction_in_pair((direction_t)d, pair)) {
            ctx->last_vehicle_departure_ms[d][movement] = ctx->green_start_ms;
        }
    }
    if (emergency) {
        set_emergency_active(ctx, 1, emergency_dir, ctx->cfg->emergency_clear_duration);
        publish_phase(ctx, PHASE_EMERGENCY_GREEN, ctx->cfg->emergency_clear_duration);
    } else {
        set_emergency_active(ctx, 0, emergency_dir, 0);
        publish_phase(ctx, phase, ctx->cfg->max_green_duration);
    }
    ctx->have_all_red_interval = 0;
    return safety_monitor(ctx, "entered_green_pair");
}

/**
 * Safely transition from the current green pair to a target pair.
 */
static int transition_to_pair(control_ctx_t *ctx, int target_pair, movement_t target_movement,
                              int emergency, direction_t emergency_dir)
{
    int old_pair = ctx->current_pair;

    if (old_pair == target_pair &&
        ctx->current_movement == target_movement &&
        ctx->known_lights[target_pair == 0 ? DIR_NORTH : DIR_EAST][target_movement] == LIGHT_GREEN) {
        if (emergency) {
            clear_walks_for_pair(ctx, target_pair, "emergency on current green pair");
            set_emergency_active(ctx, 1, emergency_dir, ctx->cfg->emergency_clear_duration);
            publish_phase(ctx, PHASE_EMERGENCY_GREEN, ctx->cfg->emergency_clear_duration);
        }
        return safety_monitor(ctx, "same_pair_green");
    }

    if (old_pair >= 0) {
        phase_t yellow_phase = yellow_phase_for(old_pair);
        publish_phase(ctx, yellow_phase, ctx->cfg->yellow_duration);
        if (command_mask(ctx, pair_mask(old_pair), ctx->current_movement, LIGHT_YELLOW) != 0) {
            return -1;
        }
        phase_wait(ctx, ctx->cfg->yellow_duration);
        if (command_mask(ctx, pair_mask(old_pair), ctx->current_movement, LIGHT_RED) != 0) {
            return -1;
        }
    }

    publish_phase(ctx, PHASE_ALL_RED, ctx->cfg->all_red_duration);
    ctx->last_all_red_start_ms = monotonic_ms();
    ctx->have_all_red_interval = 1;
    if (safety_monitor(ctx, "entered_all_red") != 0) {
        return -1;
    }
    phase_wait(ctx, ctx->cfg->all_red_duration);
    return enter_green_pair(ctx, target_pair, target_movement, emergency, emergency_dir);
}

/**
 * Safely remove any active green phase and leave the intersection all-red.
 */
static int transition_to_all_red(control_ctx_t *ctx)
{
    int old_pair = ctx->current_pair;

    if (old_pair < 0) {
        publish_phase(ctx, PHASE_ALL_RED, ctx->cfg->all_red_duration);
        return safety_monitor(ctx, "already_all_red");
    }
    publish_phase(ctx, yellow_phase_for(old_pair), ctx->cfg->yellow_duration);
    if (command_mask(ctx, pair_mask(old_pair), ctx->current_movement, LIGHT_YELLOW) != 0) {
        return -1;
    }
    phase_wait(ctx, ctx->cfg->yellow_duration);
    if (command_mask(ctx, pair_mask(old_pair), ctx->current_movement, LIGHT_RED) != 0) {
        return -1;
    }
    publish_phase(ctx, PHASE_ALL_RED, ctx->cfg->all_red_duration);
    ctx->last_all_red_start_ms = monotonic_ms();
    ctx->have_all_red_interval = 1;
    ctx->current_pair = -1;
    phase_wait(ctx, ctx->cfg->all_red_duration);
    return safety_monitor(ctx, "shutdown_all_red");
}

/**
 * Activate legal pedestrian WALK signals for the directions that are red.
 */
static void activate_pedestrians(control_ctx_t *ctx)
{
    int red_pair = opposite_pair(ctx->current_pair);
    long long now = monotonic_ms();
    long long green_end = ctx->green_start_ms + (long long)ctx->cfg->max_green_duration * 1000LL;
    long long needed = (long long)ctx->cfg->pedestrian_crossing_duration * 1000LL;
    int d;

    if (green_end - now < needed) {
        return;
    }
    if (ipc_lock(ctx->ipc->semid, SEM_PEDESTRIAN) != 0) {
        return;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        if (direction_in_pair((direction_t)d, red_pair) &&
            ctx->ipc->state->pending_pedestrians[d] &&
            !ctx->ipc->state->walk_active[d]) {
            ctx->ipc->state->pending_pedestrians[d] = 0;
            ctx->ipc->state->walk_active[d] = 1;
            ctx->ipc->state->pedestrian_walk_start_ms[d] = now;
            ctx->ipc->state->pedestrian_walk_end_ms[d] = now + needed;
            ctx->pedestrian_walk_end_ms[d] = now + needed;
            ctx->pedestrian_request_ms[d] = 0;
            ctx->pedestrian_wait_logged[d] = 0;
            send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
                      "pedestrian WALK active for %s", direction_name((direction_t)d));
        }
    }
    ctx->ipc->state->transition_seq++;
    ipc_unlock(ctx->ipc->semid, SEM_PEDESTRIAN);
    safety_monitor(ctx, "activated_pedestrians");
}

/**
 * Complete pedestrian WALK intervals whose duration has elapsed.
 */
static void complete_pedestrians(control_ctx_t *ctx)
{
    long long now = monotonic_ms();
    int d;

    if (ipc_lock(ctx->ipc->semid, SEM_PEDESTRIAN) != 0) {
        return;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        if (ctx->ipc->state->walk_active[d] && now >= ctx->pedestrian_walk_end_ms[d]) {
            ctx->ipc->state->walk_active[d] = 0;
            ctx->ipc->state->pedestrian_walk_start_ms[d] = 0;
            ctx->ipc->state->pedestrian_walk_end_ms[d] = 0;
            ctx->pedestrian_walk_end_ms[d] = 0;
            ctx->pedestrian_request_ms[d] = 0;
            ctx->pedestrian_wait_logged[d] = 0;
            send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
                      "pedestrian crossing completed for %s", direction_name((direction_t)d));
        }
    }
    ipc_unlock(ctx->ipc->semid, SEM_PEDESTRIAN);
}

/**
 * Report pedestrian wait deadline misses.
 */
static void check_pedestrian_waits(control_ctx_t *ctx)
{
    long long now = monotonic_ms();
    long long limit = (long long)ctx->cfg->max_pedestrian_wait * 1000LL;
    int d;

    if (ipc_lock(ctx->ipc->semid, SEM_PEDESTRIAN) != 0) {
        return;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        long long request_ms = ctx->pedestrian_request_ms[d] != 0 ?
                               ctx->pedestrian_request_ms[d] :
                               ctx->ipc->state->pedestrian_request_ms[d];

        if (ctx->ipc->state->pending_pedestrians[d] &&
            !ctx->pedestrian_wait_logged[d] &&
            request_ms > 0 &&
            now - request_ms > limit) {
            ctx->pedestrian_wait_logged[d] = 1;
            send_logf(ctx->ipc->msgid, LOG_TIMING_VIOLATION, "intersection_control",
                      "pedestrian wait exceeded for %s", direction_name((direction_t)d));
        }
    }
    ipc_unlock(ctx->ipc->semid, SEM_PEDESTRIAN);
}

/**
 * Choose the oldest pending emergency request.
 */
static int choose_emergency(control_ctx_t *ctx, direction_t *dir_out)
{
    long long best = 0;
    int found = 0;
    int d;

    if (ipc_lock(ctx->ipc->semid, SEM_EMERGENCY) != 0) {
        return 0;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        long long request_ms = ctx->emergency_request_ms[d];

        if (ctx->ipc->state->emergency_pending[d] &&
            request_ms > 0 &&
            (!found || request_ms < best)) {
            found = 1;
            best = request_ms;
            *dir_out = (direction_t)d;
        }
    }
    ipc_unlock(ctx->ipc->semid, SEM_EMERGENCY);
    return found;
}

/**
 * Mark one emergency request as served.
 */
static void clear_emergency_request(control_ctx_t *ctx, direction_t dir)
{
    if (ipc_lock(ctx->ipc->semid, SEM_EMERGENCY) != 0) {
        return;
    }
    ctx->ipc->state->emergency_pending[dir] = 0;
    ctx->ipc->state->emergency_request_ms[dir] = 0;
    ctx->emergency_request_ms[dir] = 0;
    ipc_unlock(ctx->ipc->semid, SEM_EMERGENCY);
}

/**
 * Serve one emergency request with safe preemption.
 */
static int serve_emergency(control_ctx_t *ctx, direction_t dir)
{
    int pair = pair_for_direction(dir);
    long long request_ms = ctx->emergency_request_ms[dir];
    long long deadline = (long long)ctx->cfg->emergency_response_deadline * 1000LL;
    long long response_ms;

    send_logf(ctx->ipc->msgid, LOG_WARN, "intersection_control",
              "emergency preemption starting for %s", direction_name(dir));
    if (transition_to_pair(ctx, pair, MOV_STRAIGHT_RIGHT, 1, dir) != 0) {
        return -1;
    }
    response_ms = monotonic_ms() - request_ms;
    if (response_ms > deadline) {
        send_logf(ctx->ipc->msgid, LOG_TIMING_VIOLATION, "intersection_control",
                  "emergency response for %s took %.3f seconds",
                  direction_name(dir), (double)response_ms / 1000.0);
    }
    phase_wait(ctx, ctx->cfg->emergency_clear_duration);
    clear_emergency_request(ctx, dir);
    set_emergency_active(ctx, 0, dir, 0);
    ctx->current_movement = MOV_STRAIGHT_RIGHT;
    publish_phase(ctx, green_phase_for(pair, MOV_STRAIGHT_RIGHT), ctx->cfg->max_green_duration);
    ctx->green_start_ms = monotonic_ms();
    send_logf(ctx->ipc->msgid, LOG_INFO, "intersection_control",
              "emergency preemption ended for %s", direction_name(dir));
    return safety_monitor(ctx, "emergency_completed");
}

/**
 * Return whether there is pending demand for a protected movement phase.
 */
static int demand_on_phase(control_ctx_t *ctx, int pair, movement_t movement)
{
    system_state_t s;
    int d;

    if (state_snapshot(ctx->ipc, &s) != 0) {
        return 0;
    }
    for (d = 0; d < DIR_COUNT; d++) {
        if (direction_in_pair((direction_t)d, pair)) {
            if (movement == MOV_LEFT && s.pending_left_vehicles[d] > 0) {
                return 1;
            }
            if (movement == MOV_STRAIGHT_RIGHT && s.pending_vehicles[d] > 0) {
                return 1;
            }
        }
        if (movement == MOV_STRAIGHT_RIGHT &&
            direction_in_pair((direction_t)d, opposite_pair(pair)) &&
            s.pending_pedestrians[d] > 0) {
            return 1;
        }
    }
    return 0;
}

/**
 * Advance through NS straight, NS left, EW straight, EW left.
 */
static void next_cycle_phase(int pair, movement_t movement, int *next_pair, movement_t *next_movement)
{
    if (pair == 0 && movement == MOV_STRAIGHT_RIGHT) {
        *next_pair = 0;
        *next_movement = MOV_LEFT;
    } else if (pair == 0) {
        *next_pair = 1;
        *next_movement = MOV_STRAIGHT_RIGHT;
    } else if (movement == MOV_STRAIGHT_RIGHT) {
        *next_pair = 1;
        *next_movement = MOV_LEFT;
    } else {
        *next_pair = 0;
        *next_movement = MOV_STRAIGHT_RIGHT;
    }
}

/**
 * Choose the next normal phase when the current phase is eligible to switch.
 */
static int should_switch_normal(control_ctx_t *ctx, int *target_pair, movement_t *target_movement)
{
    long long elapsed = monotonic_ms() - ctx->green_start_ms;
    long long min_ms = (long long)ctx->cfg->min_green_duration * 1000LL;
    long long max_ms = (long long)ctx->cfg->max_green_duration * 1000LL;
    int pair = ctx->current_pair;
    movement_t movement = ctx->current_movement;
    int i;

    if (elapsed < min_ms) {
        return 0;
    }
    *target_pair = pair;
    *target_movement = movement;
    for (i = 0; i < 4; i++) {
        next_cycle_phase(*target_pair, *target_movement, target_pair, target_movement);
        if (demand_on_phase(ctx, *target_pair, *target_movement)) {
            return elapsed >= max_ms || !demand_on_phase(ctx, pair, movement);
        }
    }
    if (elapsed >= max_ms) {
        next_cycle_phase(pair, movement, target_pair, target_movement);
        return 1;
    }
    return 0;
}

/**
 * Initialize local controller bookkeeping from the safe shared baseline.
 */
static void init_control_context(control_ctx_t *ctx, ipc_handles_t *ipc, const config_t *cfg)
{
    int d;

    memset(ctx, 0, sizeof(*ctx));
    ctx->ipc = ipc;
    ctx->cfg = cfg;
    ctx->current_pair = -1;
    ctx->current_movement = MOV_STRAIGHT_RIGHT;
    for (d = 0; d < DIR_COUNT; d++) {
        ctx->known_lights[d][MOV_STRAIGHT_RIGHT] = LIGHT_RED;
        ctx->known_lights[d][MOV_LEFT] = LIGHT_RED;
    }
}

/**
 * Command all lights to red before normal operation starts.
 */
static int initialize_all_red(control_ctx_t *ctx)
{
    publish_phase(ctx, PHASE_ALL_RED, ctx->cfg->all_red_duration);
    if (command_mask(ctx, pair_mask(0) | pair_mask(1), MOV_STRAIGHT_RIGHT, LIGHT_RED) != 0 ||
        command_mask(ctx, pair_mask(0) | pair_mask(1), MOV_LEFT, LIGHT_RED) != 0) {
        return -1;
    }
    ctx->last_all_red_start_ms = monotonic_ms();
    ctx->have_all_red_interval = 1;
    if (safety_monitor(ctx, "initial_all_red") != 0) {
        return -1;
    }
    phase_wait(ctx, ctx->cfg->all_red_duration);
    return 0;
}

/**
 * Run the finite-state machine for the four-way intersection.
 */
int run_intersection_control(ipc_handles_t *ipc, const config_t *cfg)
{
    control_ctx_t ctx;

    set_process_name("intersection_ctl");
    install_controller_signals();
    init_control_context(&ctx, ipc, cfg);
    send_logf(ipc->msgid, LOG_INFO, "intersection_control", "intersection controller started");

    if (initialize_all_red(&ctx) != 0 ||
        transition_to_pair(&ctx, 0, MOV_STRAIGHT_RIGHT, 0, DIR_NORTH) != 0) {
        state_request_shutdown(ipc);
    }

    while (!controller_stop && !state_shutdown_requested(ipc)) {
        direction_t emergency_dir;

        drain_control_events(&ctx);
        simulate_vehicle_departures(&ctx);
        complete_pedestrians(&ctx);
        check_pedestrian_waits(&ctx);
        if (choose_emergency(&ctx, &emergency_dir)) {
            if (serve_emergency(&ctx, emergency_dir) != 0) {
                break;
            }
        } else {
            int target_pair;
            movement_t target_movement;

            activate_pedestrians(&ctx);
            if (should_switch_normal(&ctx, &target_pair, &target_movement)) {
                if (transition_to_pair(&ctx, target_pair, target_movement, 0, DIR_NORTH) != 0) {
                    break;
                }
            }
            update_countdown(&ctx, ctx.green_start_ms +
                             (long long)ctx.cfg->max_green_duration * 1000LL);
        }
        safety_monitor(&ctx, "main_loop");
        sleep_ms(cfg->control_tick_ms);
    }

    transition_to_all_red(&ctx);
    set_emergency_active(&ctx, 0, DIR_NORTH, 0);
    publish_phase(&ctx, PHASE_SHUTDOWN, 0);
    send_logf(ipc->msgid, LOG_INFO, "intersection_control", "intersection controller stopped");
    return 0;
}
