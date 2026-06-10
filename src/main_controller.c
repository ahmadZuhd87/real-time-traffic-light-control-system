#include "ipc_common.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

static volatile sig_atomic_t parent_stop = 0;
static volatile sig_atomic_t parent_child_changed = 0;
static ipc_handles_t global_ipc = { -1, -1, -1, NULL };
static child_info_t children[CHILD_COUNT];
static int child_used = 0;
static int parent_owns_ipc = 0;
static struct termios saved_termios;
static volatile sig_atomic_t terminal_changed = 0;

/**
 * Return an uppercase direction name for terminal feedback.
 */
static const char *direction_upper_name(direction_t dir)
{
    switch (dir) {
    case DIR_NORTH:
        return "NORTH";
    case DIR_SOUTH:
        return "SOUTH";
    case DIR_EAST:
        return "EAST";
    case DIR_WEST:
        return "WEST";
    default:
        return "UNKNOWN";
    }
}

/**
 * Convert left-turn injection keys 5/6/7/8 to N/S/E/W.
 */
static int left_key_direction(int key, direction_t *dir)
{
    switch (key) {
    case '5':
        *dir = DIR_NORTH;
        return 0;
    case '6':
        *dir = DIR_SOUTH;
        return 0;
    case '7':
        *dir = DIR_EAST;
        return 0;
    case '8':
        *dir = DIR_WEST;
        return 0;
    default:
        return -1;
    }
}

/**
 * Restore terminal settings immediately.
 */
static void restore_terminal(void)
{
    if (terminal_changed) {
        tcsetattr(STDIN_FILENO, TCSANOW, &saved_termios);
        terminal_changed = 0;
    }
}

/**
 * Request shutdown from an async signal handler.
 */
static void parent_signal_handler(int signo)
{
    if (signo == SIGCHLD) {
        parent_child_changed = 1;
    } else {
        static const char msg[] = "\n   [INPUT] Shutdown requested\n";
        ssize_t ignored;

        restore_terminal();
        ignored = write(STDOUT_FILENO, msg, sizeof(msg) - 1);
        (void)ignored;
        parent_stop = 1;
    }
}

/**
 * Install parent signal handlers for shutdown and child reaping.
 */
static void install_parent_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = parent_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGCHLD, &sa, NULL);
}

/**
 * Remove IPC resources from the parent at process exit.
 */
static void cleanup_at_exit(void)
{
    restore_terminal();
    if (parent_owns_ipc) {
        ipc_destroy(&global_ipc);
        parent_owns_ipc = 0;
    }
}

/**
 * Put an interactive terminal into single-key non-echo mode.
 */
static void configure_terminal(void)
{
    struct termios raw;

    if (!isatty(STDIN_FILENO)) {
        return;
    }
    if (tcgetattr(STDIN_FILENO, &saved_termios) != 0) {
        return;
    }
    raw = saved_termios;
    raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
        terminal_changed = 1;
    }
}

/**
 * Send a shutdown marker to the logger so it can finish cleanly.
 */
static void send_logger_shutdown(void)
{
    ipc_message_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.mtype = MSG_LOG;
    msg.kind = EVENT_SHUTDOWN;
    msg.level = LOG_INFO;
    msg.sender_pid = getpid();
    msg.created_ms = monotonic_ms();
    snprintf(msg.source, sizeof(msg.source), "main_controller");
    snprintf(msg.text, sizeof(msg.text), "logger shutdown requested");
    ipc_send(global_ipc.msgid, &msg);
}

/**
 * Add a forked child to the parent process table.
 */
static void record_child(pid_t pid, const char *name)
{
    if (child_used >= CHILD_COUNT) {
        return;
    }
    children[child_used].pid = pid;
    snprintf(children[child_used].name, sizeof(children[child_used].name), "%s", name);
    child_used++;
}

/**
 * Find a child table index by pid.
 */
static int child_index(pid_t pid)
{
    int i;

    for (i = 0; i < child_used; i++) {
        if (children[i].pid == pid) {
            return i;
        }
    }
    return -1;
}

/**
 * Find a child name by pid for logging.
 */
static const char *child_name(pid_t pid)
{
    int idx = child_index(pid);

    return idx >= 0 ? children[idx].name : "unknown_child";
}

/**
 * Return true if a child is the logger process.
 */
static int is_logger_pid(pid_t pid)
{
    if (pid <= 0) {
        return 0;
    }
    return strcmp(child_name(pid), "logger") == 0;
}

/**
 * Fork one child role and run its entry point in the child branch.
 */
static int fork_child(const char *name, int (*entry)(ipc_handles_t *, const config_t *),
                      const config_t *cfg)
{
    pid_t pid = fork();

    if (pid < 0) {
        perror("fork");
        return -1;
    }
    if (pid == 0) {
        int rc;

        parent_owns_ipc = 0;
        rc = entry(&global_ipc, cfg);
        ipc_detach(&global_ipc);
        _exit(rc == 0 ? EXIT_SUCCESS : EXIT_FAILURE);
    }
    record_child(pid, name);
    return 0;
}

/**
 * Fork one direction-specific traffic-light process.
 */
static int fork_light(direction_t dir, const config_t *cfg)
{
    pid_t pid;
    char name[MAX_SOURCE_TEXT];

    snprintf(name, sizeof(name), "traffic_light_%s", direction_short_name(dir));
    pid = fork();
    if (pid < 0) {
        perror("fork");
        return -1;
    }
    if (pid == 0) {
        int rc;

        parent_owns_ipc = 0;
        rc = run_traffic_light(&global_ipc, cfg, dir);
        ipc_detach(&global_ipc);
        _exit(rc == 0 ? EXIT_SUCCESS : EXIT_FAILURE);
    }
    record_child(pid, name);
    return 0;
}

/**
 * Fork all child processes in dependency-friendly order.
 */
static int fork_all_children(const config_t *cfg)
{
    if (fork_child("logger", run_logger, cfg) != 0) {
        return -1;
    }
    sleep_ms(cfg->control_tick_ms);
    if (fork_light(DIR_NORTH, cfg) != 0 ||
        fork_light(DIR_SOUTH, cfg) != 0 ||
        fork_light(DIR_EAST, cfg) != 0 ||
        fork_light(DIR_WEST, cfg) != 0) {
        return -1;
    }
    if (fork_child("intersection_control", run_intersection_control, cfg) != 0 ||
        fork_child("vehicle_detector", run_vehicle_detector, cfg) != 0 ||
        fork_child("pedestrian_handler", run_pedestrian_handler, cfg) != 0 ||
        fork_child("emergency_handler", run_emergency_handler, cfg) != 0) {
        return -1;
    }
    if (cfg->enable_visualizer) {
        if (fork_child("visualizer", run_visualizer, cfg) != 0) {
            return -1;
        }
    }
    return 0;
}

/**
 * Reap any exited children and request shutdown if a core child dies early.
 */
static void reap_available_children(void)
{
    int status;
    pid_t pid;

    parent_child_changed = 0;
    while ((pid = waitpid(-1, &status, WNOHANG)) > 0) {
        const char *name = child_name(pid);
        int idx = child_index(pid);

        if (!parent_stop) {
            send_logf(global_ipc.msgid, WIFEXITED(status) && WEXITSTATUS(status) == 0 ? LOG_INFO : LOG_ERROR,
                      "main_controller", "%s exited with status %d",
                      name, WIFEXITED(status) ? WEXITSTATUS(status) : -1);
            if (!is_logger_pid(pid) && strcmp(name, "visualizer") != 0) {
                parent_stop = 1;
            }
        }
        if (idx >= 0) {
            children[idx].pid = -1;
        }
    }
}

/**
 * Route one terminal key to an injected controller event.
 */
static int handle_key(int ch)
{
    direction_t dir;

    if (ch == 'q' || ch == 'Q') {
        printf("   [INPUT] Shutdown requested\n");
        fflush(stdout);
        send_logf(global_ipc.msgid, LOG_INFO, "main_controller", "keyboard requested shutdown");
        return -1;
    }
    if ((ch == 'n' || ch == 's' || ch == 'e' || ch == 'w') && direction_from_key(ch, &dir) == 0) {
        publish_vehicle_arrival_for_movement(&global_ipc, dir, MOV_STRAIGHT_RIGHT);
        send_vehicle_event(global_ipc.msgid, dir, MOV_STRAIGHT_RIGHT, "main_controller");
        printf("   [INPUT] Straight/right vehicle injected from %s\n", direction_upper_name(dir));
        fflush(stdout);
        send_logf(global_ipc.msgid, LOG_INFO, "main_controller",
                  "manual straight/right vehicle arrival injected for %s", direction_name(dir));
    } else if (left_key_direction(ch, &dir) == 0) {
        publish_vehicle_arrival_for_movement(&global_ipc, dir, MOV_LEFT);
        send_vehicle_event(global_ipc.msgid, dir, MOV_LEFT, "main_controller");
        printf("   [INPUT] LEFT-turn vehicle injected from %s\n", direction_upper_name(dir));
        fflush(stdout);
        send_logf(global_ipc.msgid, LOG_INFO, "main_controller",
                  "manual left-turn vehicle arrival injected for %s", direction_name(dir));
    } else if ((ch == 'N' || ch == 'S' || ch == 'E' || ch == 'W') && direction_from_key(ch, &dir) == 0) {
        publish_pedestrian_request(&global_ipc, dir);
        send_control_event(global_ipc.msgid, EVENT_PEDESTRIAN, dir, "main_controller");
        printf("   [INPUT] Pedestrian request for %s crossing\n", direction_upper_name(dir));
        fflush(stdout);
        send_logf(global_ipc.msgid, LOG_INFO, "main_controller",
                  "manual pedestrian request injected for %s", direction_name(dir));
    } else if ((ch == '1' || ch == '2' || ch == '3' || ch == '4') && direction_from_key(ch, &dir) == 0) {
        publish_emergency_request(&global_ipc, dir);
        send_control_event(global_ipc.msgid, EVENT_EMERGENCY, dir, "main_controller");
        printf("   [INPUT] EMERGENCY vehicle from %s\n", direction_upper_name(dir));
        fflush(stdout);
        send_logf(global_ipc.msgid, LOG_WARN, "main_controller",
                  "manual emergency injected for %s", direction_name(dir));
    } else if (ch != '\r' && ch != '\n') {
        if (isprint((unsigned char)ch)) {
            printf("   [INPUT] Unknown key: '%c'\n", ch);
        } else {
            printf("   [INPUT] Unknown key: 0x%02x\n", (unsigned int)(unsigned char)ch);
        }
        fflush(stdout);
    }
    return 0;
}

/**
 * Poll standard input for single-key commands.
 */
static void poll_terminal(const config_t *cfg)
{
    fd_set rfds;
    struct timeval tv;
    int rc;

    FD_ZERO(&rfds);
    FD_SET(STDIN_FILENO, &rfds);
    tv.tv_sec = cfg->parent_poll_timeout_ms / 1000;
    tv.tv_usec = (cfg->parent_poll_timeout_ms % 1000) * 1000;
    rc = select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv);
    if (rc > 0 && FD_ISSET(STDIN_FILENO, &rfds)) {
        unsigned char ch;
        ssize_t got = read(STDIN_FILENO, &ch, 1);

        if (got == 1 && handle_key((int)ch) != 0) {
            parent_stop = 1;
        }
    }
}

/**
 * Return whether a named child still appears to be alive.
 */
static int named_child_alive(const char *name)
{
    int i;

    for (i = 0; i < child_used; i++) {
        if (children[i].pid > 0 &&
            strcmp(children[i].name, name) == 0 &&
            kill(children[i].pid, 0) == 0) {
            return 1;
        }
    }
    return 0;
}

/**
 * Wait for one named child to exit.
 */
static void wait_for_named_child(const config_t *cfg, const char *name)
{
    long long deadline = monotonic_ms() + (long long)cfg->shutdown_timeout_ms;

    while (monotonic_ms() < deadline && named_child_alive(name)) {
        reap_available_children();
        sleep_ms(cfg->control_tick_ms);
    }
}

/**
 * Wait for children to exit voluntarily.
 */
static void wait_for_children(const config_t *cfg, int include_logger)
{
    long long deadline = monotonic_ms() + (long long)cfg->shutdown_timeout_ms;

    while (monotonic_ms() < deadline) {
        int alive = 0;
        int i;

        reap_available_children();
        for (i = 0; i < child_used; i++) {
            if (children[i].pid <= 0 ||
                (!include_logger && is_logger_pid(children[i].pid)) ||
                kill(children[i].pid, 0) != 0) {
                continue;
            }
            alive++;
        }
        if (alive == 0) {
            return;
        }
        sleep_ms(cfg->control_tick_ms);
    }
}

/**
 * Force any still-running child processes to exit.
 */
static void kill_remaining_children(int include_logger)
{
    int i;

    for (i = 0; i < child_used; i++) {
        if (children[i].pid <= 0 ||
            (!include_logger && is_logger_pid(children[i].pid))) {
            continue;
        }
        if (kill(children[i].pid, 0) == 0) {
            kill(children[i].pid, SIGKILL);
        }
    }
    while (waitpid(-1, NULL, WNOHANG) > 0) {
    }
}

/**
 * Run parent shutdown sequencing.
 */
static void graceful_shutdown(const config_t *cfg)
{
    send_logf(global_ipc.msgid, LOG_INFO, "main_controller", "graceful shutdown started");
    send_control_event(global_ipc.msgid, EVENT_SHUTDOWN, DIR_NORTH, "main_controller");
    wait_for_named_child(cfg, "intersection_control");
    state_request_shutdown(&global_ipc);
    wait_for_children(cfg, 0);
    kill_remaining_children(0);
    send_logger_shutdown();
    wait_for_children(cfg, 1);
    kill_remaining_children(1);
}

/**
 * Print a short interactive help banner.
 */
static void print_controls(void)
{
    printf("\nControls: n/s/e/w straight-right vehicle, 5/6/7/8 left-turn vehicle (N/S/E/W)\n");
    printf("          N/S/E/W pedestrian, 1/2/3/4 emergency, q quit\n");
    printf("Press keys directly when running in an interactive terminal.\n\n");
    fflush(stdout);
}

/**
 * Program entry point for the parent main_controller process.
 */
int main(int argc, char **argv)
{
    config_t cfg;
    char errbuf[256];

    if (argc != 2) {
        fprintf(stderr, "usage: %s config.txt\n", argv[0]);
        return EXIT_FAILURE;
    }
    if (config_load(argv[1], &cfg, errbuf, sizeof(errbuf)) != 0) {
        fprintf(stderr, "configuration error: %s\n", errbuf);
        return EXIT_FAILURE;
    }
    config_print(&cfg);
    if (ipc_create(&global_ipc) != 0) {
        cleanup_at_exit();
        return EXIT_FAILURE;
    }
    parent_owns_ipc = 1;
    atexit(cleanup_at_exit);
    install_parent_signals();
    configure_terminal();
    print_controls();
    send_logf(global_ipc.msgid, LOG_INFO, "main_controller", "main controller starting");

    if (fork_all_children(&cfg) != 0) {
        parent_stop = 1;
    }

    while (!parent_stop) {
        if (parent_child_changed) {
            reap_available_children();
        }
        poll_terminal(&cfg);
    }

    graceful_shutdown(&cfg);
    ipc_detach(&global_ipc);
    return EXIT_SUCCESS;
}
