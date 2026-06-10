#include "ipc_common.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t logger_stop = 0;

/**
 * Remember that the logger should exit after the current receive operation.
 */
static void logger_signal_handler(int signo)
{
    (void)signo;
    logger_stop = 1;
}

/**
 * Install simple termination handlers for the logger process.
 */
static void install_logger_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = logger_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Format a wall-clock timestamp with millisecond precision.
 */
static void timestamp_now(char *buf, size_t len)
{
    struct timespec ts;
    struct tm tm_info;

    clock_gettime(CLOCK_REALTIME, &ts);
    localtime_r(&ts.tv_sec, &tm_info);
    strftime(buf, len, "%Y-%m-%d %H:%M:%S", &tm_info);
    snprintf(buf + strlen(buf), len - strlen(buf), ".%03ld", ts.tv_nsec / 1000000L);
}

/**
 * Write one already-routed event message to the log file.
 */
static void write_log_entry(FILE *fp, const ipc_message_t *msg)
{
    char stamp[64];

    timestamp_now(stamp, sizeof(stamp));
    fprintf(fp, "[%s] [%s] [%s] %s\n",
            stamp, log_level_name(msg->level), msg->source, msg->text);
    fflush(fp);
}

/**
 * Run the single-writer event logger process.
 */
int run_logger(ipc_handles_t *ipc, const config_t *cfg)
{
    FILE *fp;
    ipc_message_t msg;

    set_process_name("logger");
    install_logger_signals();
    fp = fopen(cfg->log_file, "a");
    if (fp == NULL) {
        fprintf(stderr, "logger: cannot open %s: %s\n", cfg->log_file, strerror(errno));
        return 1;
    }
    send_logf(ipc->msgid, LOG_INFO, "logger", "logger process started");

    while (!logger_stop) {
        if (ipc_recv_blocking(ipc->msgid, MSG_LOG, &msg) != 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        write_log_entry(fp, &msg);
        if (msg.kind == EVENT_SHUTDOWN) {
            break;
        }
    }

    fclose(fp);
    return 0;
}
