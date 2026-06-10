#include "ipc_common.h"

#include <math.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t detector_stop = 0;

/**
 * Mark the vehicle detector for shutdown.
 */
static void detector_signal_handler(int signo)
{
    (void)signo;
    detector_stop = 1;
}

/**
 * Install signal handlers for the vehicle detector.
 */
static void install_detector_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = detector_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Decide whether a Poisson arrival happens during a tick.
 */
static int poisson_arrival(double rate_per_min, int tick_ms, unsigned int *seed)
{
    double lambda_per_sec = rate_per_min / 60.0;
    double dt = (double)tick_ms / 1000.0;
    double p = 1.0 - exp(-lambda_per_sec * dt);
    double r = (double)rand_r(seed) / ((double)RAND_MAX + 1.0);

    return r < p;
}

/**
 * Run the simulated vehicle detector process.
 */
int run_vehicle_detector(ipc_handles_t *ipc, const config_t *cfg)
{
    unsigned int seed = cfg->rng_seed ^ 0x564548U ^ (unsigned int)getpid();
    int d;

    set_process_name("vehicle_detector");
    install_detector_signals();
    send_logf(ipc->msgid, LOG_INFO, "vehicle_detector", "vehicle detector process started");

    while (!detector_stop && !state_shutdown_requested(ipc)) {
        for (d = 0; d < DIR_COUNT; d++) {
            if (poisson_arrival(cfg->vehicle_rate_per_min[d], cfg->detector_tick_ms, &seed)) {
                publish_vehicle_arrival_for_movement(ipc, (direction_t)d, MOV_STRAIGHT_RIGHT);
                send_vehicle_event(ipc->msgid, (direction_t)d, MOV_STRAIGHT_RIGHT, "vehicle_detector");
                send_logf(ipc->msgid, LOG_INFO, "vehicle_detector",
                          "straight/right vehicle detected from %s", direction_name((direction_t)d));
            }
            if (poisson_arrival(cfg->vehicle_left_rate_per_min[d], cfg->detector_tick_ms, &seed)) {
                publish_vehicle_arrival_for_movement(ipc, (direction_t)d, MOV_LEFT);
                send_vehicle_event(ipc->msgid, (direction_t)d, MOV_LEFT, "vehicle_detector");
                send_logf(ipc->msgid, LOG_INFO, "vehicle_detector",
                          "left-turn vehicle detected from %s", direction_name((direction_t)d));
            }
        }
        sleep_ms(cfg->detector_tick_ms);
    }

    send_logf(ipc->msgid, LOG_INFO, "vehicle_detector", "vehicle detector process stopped");
    return 0;
}
