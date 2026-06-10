#include "ipc_common.h"

#include <math.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t emergency_stop = 0;

/**
 * Mark the emergency handler for shutdown.
 */
static void emergency_signal_handler(int signo)
{
    (void)signo;
    emergency_stop = 1;
}

/**
 * Install signal handlers for the emergency handler.
 */
static void install_emergency_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = emergency_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Decide whether an emergency vehicle detection happens during a tick.
 */
static int emergency_arrival(double rate_per_min, int tick_ms, unsigned int *seed)
{
    double lambda_per_sec = rate_per_min / 60.0;
    double dt = (double)tick_ms / 1000.0;
    double p = 1.0 - exp(-lambda_per_sec * dt);
    double r = (double)rand_r(seed) / ((double)RAND_MAX + 1.0);

    return r < p;
}

/**
 * Run the simulated emergency vehicle detector process.
 */
int run_emergency_handler(ipc_handles_t *ipc, const config_t *cfg)
{
    unsigned int seed = cfg->rng_seed ^ 0x454d47U ^ (unsigned int)getpid();
    int d;

    set_process_name("emergency_handler");
    install_emergency_signals();
    send_logf(ipc->msgid, LOG_INFO, "emergency_handler", "emergency handler process started");

    while (!emergency_stop && !state_shutdown_requested(ipc)) {
        for (d = 0; d < DIR_COUNT; d++) {
            if (emergency_arrival(cfg->emergency_rate_per_min[d], cfg->emergency_tick_ms, &seed)) {
                publish_emergency_request(ipc, (direction_t)d);
                send_control_event(ipc->msgid, EVENT_EMERGENCY, (direction_t)d, "emergency_handler");
                send_logf(ipc->msgid, LOG_WARN, "emergency_handler",
                          "emergency vehicle detected from %s", direction_name((direction_t)d));
            }
        }
        sleep_ms(cfg->emergency_tick_ms);
    }

    send_logf(ipc->msgid, LOG_INFO, "emergency_handler", "emergency handler process stopped");
    return 0;
}
