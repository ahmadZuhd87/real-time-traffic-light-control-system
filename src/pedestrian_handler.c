#include "ipc_common.h"

#include <math.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t pedestrian_stop = 0;

/**
 * Mark the pedestrian handler for shutdown.
 */
static void pedestrian_signal_handler(int signo)
{
    (void)signo;
    pedestrian_stop = 1;
}

/**
 * Install signal handlers for the pedestrian handler.
 */
static void install_pedestrian_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = pedestrian_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Decide whether a Poisson pedestrian button press happens during a tick.
 */
static int pedestrian_arrival(double rate_per_min, int tick_ms, unsigned int *seed)
{
    double lambda_per_sec = rate_per_min / 60.0;
    double dt = (double)tick_ms / 1000.0;
    double p = 1.0 - exp(-lambda_per_sec * dt);
    double r = (double)rand_r(seed) / ((double)RAND_MAX + 1.0);

    return r < p;
}

/**
 * Run the simulated pedestrian button process.
 */
int run_pedestrian_handler(ipc_handles_t *ipc, const config_t *cfg)
{
    unsigned int seed = cfg->rng_seed ^ 0x504544U ^ (unsigned int)getpid();
    int d;

    set_process_name("ped_handler");
    install_pedestrian_signals();
    send_logf(ipc->msgid, LOG_INFO, "pedestrian_handler", "pedestrian handler process started");

    while (!pedestrian_stop && !state_shutdown_requested(ipc)) {
        for (d = 0; d < DIR_COUNT; d++) {
            if (pedestrian_arrival(cfg->pedestrian_rate_per_min[d], cfg->pedestrian_tick_ms, &seed)) {
                publish_pedestrian_request(ipc, (direction_t)d);
                send_control_event(ipc->msgid, EVENT_PEDESTRIAN, (direction_t)d, "pedestrian_handler");
                send_logf(ipc->msgid, LOG_INFO, "pedestrian_handler",
                          "pedestrian button pressed for %s crossing", direction_name((direction_t)d));
            }
        }
        sleep_ms(cfg->pedestrian_tick_ms);
    }

    send_logf(ipc->msgid, LOG_INFO, "pedestrian_handler", "pedestrian handler process stopped");
    return 0;
}
