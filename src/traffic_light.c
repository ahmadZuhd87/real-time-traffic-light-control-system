#include "ipc_common.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t light_stop = 0;

/**
 * Mark a traffic-light process for shutdown.
 */
static void light_signal_handler(int signo)
{
    (void)signo;
    light_stop = 1;
}

/**
 * Install signal handlers for a traffic-light process.
 */
static void install_light_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = light_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Write this light's state into shared memory under the lights semaphore.
 */
static int publish_light_state(ipc_handles_t *ipc, direction_t dir,
                               movement_t movement, light_state_t state)
{
    if (ipc_lock(ipc->semid, SEM_LIGHTS) != 0) {
        return -1;
    }
    if (movement == MOV_LEFT) {
        ipc->state->left_lights[dir] = state;
    } else {
        ipc->state->lights[dir] = state;
    }
    ipc->state->transition_seq++;
    ipc_unlock(ipc->semid, SEM_LIGHTS);
    return 0;
}

/**
 * Send an acknowledgement to the controller after applying a light command.
 */
static void send_light_ack(ipc_handles_t *ipc, direction_t dir,
                           movement_t movement, light_state_t state)
{
    ipc_message_t ack;

    memset(&ack, 0, sizeof(ack));
    ack.mtype = MSG_LIGHT_ACK;
    ack.kind = EVENT_LIGHT_ACK;
    ack.direction = (int)dir;
    ack.movement = (int)movement;
    ack.value = (int)state;
    ack.sender_pid = getpid();
    ack.created_ms = monotonic_ms();
    snprintf(ack.source, sizeof(ack.source), "traffic_light_%s", direction_short_name(dir));
    snprintf(ack.text, sizeof(ack.text), "%s %s is %s",
             direction_name(dir), movement_name(movement), light_state_name(state));
    ipc_send(ipc->msgid, &ack);
}

/**
 * Apply one command, refusing unsafe direct green-to-red jumps.
 */
static light_state_t apply_command(ipc_handles_t *ipc, direction_t dir,
                                   movement_t movement, light_state_t current,
                                   light_state_t requested)
{
    char source[MAX_SOURCE_TEXT];

    snprintf(source, sizeof(source), "traffic_light_%s", direction_short_name(dir));
    if (current == LIGHT_GREEN && requested == LIGHT_RED) {
        send_logf(ipc->msgid, LOG_SAFETY_VIOLATION, source,
                  "[%s %s] Refusing unsafe GREEN->RED command",
                  direction_name(dir), movement_name(movement));
        return current;
    }
    publish_light_state(ipc, dir, movement, requested);
    send_light_ack(ipc, dir, movement, requested);
    send_logf(ipc->msgid, LOG_INFO, source, "%s %s light changed to %s",
              direction_name(dir), movement_name(movement), light_state_name(requested));
    return requested;
}

/**
 * Run one direction-specific traffic-light process.
 */
int run_traffic_light(ipc_handles_t *ipc, const config_t *cfg, direction_t dir)
{
    ipc_message_t msg;
    light_state_t current[MOV_COUNT] = { LIGHT_RED, LIGHT_RED };
    char pname[MAX_SOURCE_TEXT];

    snprintf(pname, sizeof(pname), "traffic_light_%s", direction_short_name(dir));
    set_process_name(pname);
    install_light_signals();
    publish_light_state(ipc, dir, MOV_STRAIGHT_RIGHT, LIGHT_RED);
    publish_light_state(ipc, dir, MOV_LEFT, LIGHT_RED);
    send_logf(ipc->msgid, LOG_INFO, pname, "traffic light process started");

    while (!light_stop && !state_shutdown_requested(ipc)) {
        if (ipc_recv_nowait(ipc->msgid, message_type_for_light(dir), &msg) == 0) {
            if (msg.kind == EVENT_LIGHT_COMMAND) {
                movement_t movement = msg.movement == (int)MOV_LEFT ? MOV_LEFT : MOV_STRAIGHT_RIGHT;

                current[movement] = apply_command(ipc, dir, movement,
                                                  current[movement], (light_state_t)msg.value);
            } else if (msg.kind == EVENT_SHUTDOWN) {
                break;
            }
        } else if (errno != ENOMSG && errno != EINTR) {
            send_logf(ipc->msgid, LOG_ERROR, pname, "msgrcv failed: %s", strerror(errno));
            break;
        }
        sleep_ms(cfg->control_tick_ms);
    }

    for (int m = 0; m < MOV_COUNT; m++) {
        if (current[m] == LIGHT_GREEN) {
            publish_light_state(ipc, dir, (movement_t)m, LIGHT_YELLOW);
            send_logf(ipc->msgid, LOG_INFO, pname,
                      "shutdown transition forced %s %s to YELLOW before RED",
                      direction_name(dir), movement_name((movement_t)m));
            sleep_ms(cfg->yellow_duration * 1000);
        }
        publish_light_state(ipc, dir, (movement_t)m, LIGHT_RED);
    }
    send_logf(ipc->msgid, LOG_INFO, pname, "traffic light process stopped");
    return 0;
}
