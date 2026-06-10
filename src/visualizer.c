#include "ipc_common.h"

#include <GL/glut.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define TWO_PI_F 6.283185307f

typedef struct {
    float x;
    float y;
} point2f_t;

typedef struct {
    float r;
    float g;
    float b;
} color3f_t;

static volatile sig_atomic_t visualizer_stop = 0;
static ipc_handles_t *vis_ipc = NULL;
static config_t vis_cfg;
static system_state_t vis_snapshot;
static char event_lines[MAX_EVENT_LINES][EVENT_LINE_TEXT];
static int event_line_count = 0;

/**
 * Mark the visualizer process for shutdown.
 */
static void visualizer_signal_handler(int signo)
{
    (void)signo;
    visualizer_stop = 1;
}

/**
 * Install visualizer termination handlers.
 */
static void install_visualizer_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = visualizer_signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

/**
 * Clamp a floating-point value to a range.
 */
static float clampf_local(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/**
 * Set the current OpenGL color from a small RGB struct.
 */
static void set_color(color3f_t color)
{
    glColor3f(color.r, color.g, color.b);
}

/**
 * Draw bitmap text in normalized OpenGL coordinates.
 */
static void draw_text(float x, float y, const char *text, void *font)
{
    const char *p;

    glRasterPos2f(x, y);
    for (p = text; *p != '\0'; p++) {
        glutBitmapCharacter(font, *p);
    }
}

/**
 * Draw a filled axis-aligned rectangle.
 */
static void draw_rect(float cx, float cy, float w, float h)
{
    glBegin(GL_QUADS);
    glVertex2f(cx - w * 0.5f, cy - h * 0.5f);
    glVertex2f(cx + w * 0.5f, cy - h * 0.5f);
    glVertex2f(cx + w * 0.5f, cy + h * 0.5f);
    glVertex2f(cx - w * 0.5f, cy + h * 0.5f);
    glEnd();
}

/**
 * Draw a filled circle with the configured number of segments.
 */
static void draw_circle(float cx, float cy, float radius, int segments)
{
    int i;

    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);
    for (i = 0; i <= segments; i++) {
        float a = (float)i * TWO_PI_F / (float)segments;

        glVertex2f(cx + radius * cosf(a), cy + radius * sinf(a));
    }
    glEnd();
}

/**
 * Return a distinct vehicle color for each approach.
 */
static color3f_t vehicle_color(direction_t dir)
{
    switch (dir) {
    case DIR_NORTH:
        return (color3f_t){ 0.12f, 0.42f, 0.95f };
    case DIR_SOUTH:
        return (color3f_t){ 0.95f, 0.48f, 0.10f };
    case DIR_EAST:
        return (color3f_t){ 0.05f, 0.78f, 0.86f };
    case DIR_WEST:
        return (color3f_t){ 0.85f, 0.20f, 0.82f };
    default:
        return (color3f_t){ 0.70f, 0.70f, 0.70f };
    }
}

/**
 * Set OpenGL color for a light state.
 */
static void set_light_color(light_state_t state)
{
    if (state == LIGHT_GREEN) {
        glColor3f(0.05f, 0.75f, 0.18f);
    } else if (state == LIGHT_YELLOW) {
        glColor3f(0.95f, 0.76f, 0.08f);
    } else {
        glColor3f(0.78f, 0.08f, 0.08f);
    }
}

/**
 * Draw zebra stripes for one crosswalk.
 */
static void draw_crosswalk(direction_t dir)
{
    int i;

    glColor3f(0.88f, 0.88f, 0.82f);
    if (dir == DIR_NORTH || dir == DIR_SOUTH) {
        float y = dir == DIR_NORTH ? 0.31f : -0.31f;

        for (i = 0; i < 6; i++) {
            float x = -0.20f + (float)i * 0.08f;

            draw_rect(x, y, 0.032f, 0.105f);
        }
    } else {
        float x = dir == DIR_EAST ? 0.31f : -0.31f;

        for (i = 0; i < 6; i++) {
            float y = -0.20f + (float)i * 0.08f;

            draw_rect(x, y, 0.105f, 0.032f);
        }
    }
}

/**
 * Draw the road background for a four-way intersection.
 */
static void draw_intersection(void)
{
    int d;

    glColor3f(0.11f, 0.16f, 0.13f);
    glBegin(GL_QUADS);
    glVertex2f(-1.0f, -1.0f);
    glVertex2f(1.0f, -1.0f);
    glVertex2f(1.0f, 1.0f);
    glVertex2f(-1.0f, 1.0f);
    glEnd();

    glColor3f(0.18f, 0.18f, 0.18f);
    glBegin(GL_QUADS);
    glVertex2f(-0.24f, -1.0f);
    glVertex2f(0.24f, -1.0f);
    glVertex2f(0.24f, 1.0f);
    glVertex2f(-0.24f, 1.0f);
    glVertex2f(-1.0f, -0.24f);
    glVertex2f(1.0f, -0.24f);
    glVertex2f(1.0f, 0.24f);
    glVertex2f(-1.0f, 0.24f);
    glEnd();

    glColor3f(0.85f, 0.85f, 0.72f);
    glBegin(GL_LINES);
    glVertex2f(0.0f, -1.0f);
    glVertex2f(0.0f, -0.36f);
    glVertex2f(0.0f, 0.36f);
    glVertex2f(0.0f, 1.0f);
    glVertex2f(-1.0f, 0.0f);
    glVertex2f(-0.36f, 0.0f);
    glVertex2f(0.36f, 0.0f);
    glVertex2f(1.0f, 0.0f);
    glEnd();

    for (d = 0; d < DIR_COUNT; d++) {
        draw_crosswalk((direction_t)d);
    }
}

/**
 * Draw a direction arrow/triangle on the front of a vehicle.
 */
static void draw_vehicle_front(direction_t dir, float x, float y, float w, float h)
{
    glColor3f(0.03f, 0.03f, 0.03f);
    glBegin(GL_TRIANGLES);
    if (dir == DIR_NORTH) {
        glVertex2f(x, y - h * 0.62f);
        glVertex2f(x - w * 0.22f, y - h * 0.34f);
        glVertex2f(x + w * 0.22f, y - h * 0.34f);
    } else if (dir == DIR_SOUTH) {
        glVertex2f(x, y + h * 0.62f);
        glVertex2f(x - w * 0.22f, y + h * 0.34f);
        glVertex2f(x + w * 0.22f, y + h * 0.34f);
    } else if (dir == DIR_EAST) {
        glVertex2f(x - w * 0.62f, y);
        glVertex2f(x - w * 0.34f, y - h * 0.22f);
        glVertex2f(x - w * 0.34f, y + h * 0.22f);
    } else {
        glVertex2f(x + w * 0.62f, y);
        glVertex2f(x + w * 0.34f, y - h * 0.22f);
        glVertex2f(x + w * 0.34f, y + h * 0.22f);
    }
    glEnd();
}

/**
 * Draw one vehicle body, optionally with emergency styling.
 */
static void draw_vehicle(direction_t dir, movement_t movement, float x, float y, float scale,
                         color3f_t body, int emergency)
{
    float w = (dir == DIR_NORTH || dir == DIR_SOUTH) ? 0.070f : 0.115f;
    float h = (dir == DIR_NORTH || dir == DIR_SOUTH) ? 0.115f : 0.070f;

    w *= scale;
    h *= scale;
    set_color(body);
    draw_rect(x, y, w, h);
    glColor3f(0.92f, 0.96f, 1.0f);
    draw_rect(x, y, w * 0.46f, h * 0.38f);
    draw_vehicle_front(dir, x, y, w, h);
    if (!emergency && movement == MOV_LEFT) {
        glColor3f(1.0f, 1.0f, 1.0f);
        draw_text(x - 0.018f, y - 0.012f, "L", GLUT_BITMAP_HELVETICA_12);
    }
    if (emergency) {
        int flash = (glutGet(GLUT_ELAPSED_TIME) / vis_cfg.emergency_flash_period_ms) % 2;

        glColor3f(flash ? 0.10f : 0.95f, 0.10f, flash ? 0.95f : 0.10f);
        draw_circle(x - w * 0.18f, y + h * 0.58f, 0.016f * scale, 16);
        glColor3f(flash ? 0.95f : 0.10f, 0.10f, flash ? 0.10f : 0.95f);
        draw_circle(x + w * 0.18f, y + h * 0.58f, 0.016f * scale, 16);
    }
}

/**
 * Compute a queue slot position for a waiting vehicle.
 */
static point2f_t queue_slot(direction_t dir, movement_t movement, int index)
{
    float spacing = 0.087f;
    float lane = movement == MOV_LEFT ? 0.075f : 0.0f;

    switch (dir) {
    case DIR_NORTH:
        return (point2f_t){ -0.105f - lane, 0.40f + (float)index * spacing };
    case DIR_SOUTH:
        return (point2f_t){ 0.105f + lane, -0.40f - (float)index * spacing };
    case DIR_EAST:
        return (point2f_t){ 0.40f + (float)index * spacing, 0.105f + lane };
    case DIR_WEST:
        return (point2f_t){ -0.40f - (float)index * spacing, -0.105f - lane };
    default:
        return (point2f_t){ 0.0f, 0.0f };
    }
}

/**
 * Draw the overflow text for vehicles beyond the visible queue cap.
 */
static void draw_vehicle_overflow(direction_t dir, movement_t movement, int more, int visible)
{
    char text[32];
    point2f_t p = queue_slot(dir, movement, visible);

    snprintf(text, sizeof(text), "+%d %s", more, movement_short_name(movement));
    glColor3f(0.95f, 0.95f, 0.90f);
    draw_text(p.x - 0.055f, p.y, text, GLUT_BITMAP_HELVETICA_12);
}

/**
 * Draw queued vehicles in all four approach lanes.
 */
static void draw_vehicle_queues(void)
{
    int d;
    int cap = vis_cfg.max_visible_vehicles_per_lane;

    for (d = 0; d < DIR_COUNT; d++) {
        int m;

        for (m = 0; m < MOV_COUNT; m++) {
            movement_t movement = (movement_t)m;
            int count = movement == MOV_LEFT ?
                        vis_snapshot.pending_left_vehicles[d] :
                        vis_snapshot.pending_vehicles[d];
            int visible = count < cap ? count : cap;
            int i;

            for (i = visible - 1; i >= 0; i--) {
                point2f_t p = queue_slot((direction_t)d, movement, i);

                draw_vehicle((direction_t)d, movement, p.x, p.y, 0.92f,
                             vehicle_color((direction_t)d), 0);
            }
            if (count > visible) {
                draw_vehicle_overflow((direction_t)d, movement, count - visible, visible);
            }
        }
    }
}

/**
 * Compute the emergency vehicle's animated position through the intersection.
 */
static point2f_t emergency_position(direction_t dir, float progress)
{
    progress = clampf_local(progress, 0.0f, 1.0f);
    switch (dir) {
    case DIR_NORTH:
        return (point2f_t){ -0.105f, 0.76f - progress * 1.25f };
    case DIR_SOUTH:
        return (point2f_t){ 0.105f, -0.76f + progress * 1.25f };
    case DIR_EAST:
        return (point2f_t){ 0.76f - progress * 1.25f, 0.105f };
    case DIR_WEST:
        return (point2f_t){ -0.76f + progress * 1.25f, -0.105f };
    default:
        return (point2f_t){ 0.0f, 0.0f };
    }
}

/**
 * Draw the active emergency vehicle with flashing red/blue styling.
 */
static void draw_emergency_vehicle(void)
{
    long long now = monotonic_ms();
    long long start = vis_snapshot.emergency_active_start_ms;
    long long end = vis_snapshot.emergency_active_end_ms;
    float progress;
    int flash;
    color3f_t body;
    point2f_t p;

    if (!vis_snapshot.emergency_active || end <= start) {
        return;
    }
    progress = (float)(now - start) / (float)(end - start);
    p = emergency_position(vis_snapshot.emergency_dir, progress);
    flash = (glutGet(GLUT_ELAPSED_TIME) / vis_cfg.emergency_flash_period_ms) % 2;
    body = flash ? (color3f_t){ 0.05f, 0.18f, 0.95f } :
                   (color3f_t){ 0.95f, 0.05f, 0.08f };
    draw_vehicle(vis_snapshot.emergency_dir, MOV_STRAIGHT_RIGHT, p.x, p.y, 1.35f, body, 1);
    glColor3f(1.0f, 1.0f, 1.0f);
    draw_text(p.x - 0.085f, p.y + 0.125f, "EMERGENCY", GLUT_BITMAP_HELVETICA_12);
}

/**
 * Draw one traffic-light indicator and label.
 */
static void draw_light(direction_t dir, movement_t movement, float x, float y)
{
    light_state_t state = movement == MOV_LEFT ?
                          vis_snapshot.left_lights[dir] :
                          vis_snapshot.lights[dir];

    glColor3f(0.05f, 0.05f, 0.05f);
    draw_circle(x, y, 0.075f, 32);
    set_light_color(state);
    draw_circle(x, y, 0.055f, 32);
    glColor3f(1.0f, 1.0f, 1.0f);
    draw_text(x - 0.030f, y - 0.14f, movement_short_name(movement), GLUT_BITMAP_HELVETICA_12);
    draw_text(x - 0.018f, y + 0.10f, direction_short_name(dir), GLUT_BITMAP_HELVETICA_18);
}

/**
 * Draw all four traffic-light indicators.
 */
static void draw_lights(void)
{
    draw_light(DIR_NORTH, MOV_STRAIGHT_RIGHT, -0.37f, 0.54f);
    draw_light(DIR_NORTH, MOV_LEFT, -0.25f, 0.54f);
    draw_light(DIR_SOUTH, MOV_STRAIGHT_RIGHT, 0.37f, -0.54f);
    draw_light(DIR_SOUTH, MOV_LEFT, 0.25f, -0.54f);
    draw_light(DIR_EAST, MOV_STRAIGHT_RIGHT, 0.54f, 0.37f);
    draw_light(DIR_EAST, MOV_LEFT, 0.54f, 0.25f);
    draw_light(DIR_WEST, MOV_STRAIGHT_RIGHT, -0.54f, -0.37f);
    draw_light(DIR_WEST, MOV_LEFT, -0.54f, -0.25f);
}

/**
 * Draw a stick figure with optional walking leg swing.
 */
static void draw_stick_figure(float x, float y, float scale, color3f_t color, float stride_phase)
{
    float swing = sinf(stride_phase) * 0.025f * scale;

    set_color(color);
    draw_circle(x, y + 0.050f * scale, 0.020f * scale, 18);
    glBegin(GL_LINES);
    glVertex2f(x, y + 0.028f * scale);
    glVertex2f(x, y - 0.030f * scale);
    glVertex2f(x, y + 0.005f * scale);
    glVertex2f(x - 0.035f * scale, y - 0.015f * scale - swing);
    glVertex2f(x, y + 0.005f * scale);
    glVertex2f(x + 0.035f * scale, y - 0.015f * scale + swing);
    glVertex2f(x, y - 0.030f * scale);
    glVertex2f(x - 0.030f * scale - swing, y - 0.080f * scale);
    glVertex2f(x, y - 0.030f * scale);
    glVertex2f(x + 0.030f * scale + swing, y - 0.080f * scale);
    glEnd();
}

/**
 * Draw a static pedestrian waiting indicator.
 */
static void draw_waiting_pedestrian(direction_t dir, float x, float y)
{
    color3f_t color;

    if (vis_snapshot.pending_pedestrians[dir] && !vis_snapshot.walk_active[dir]) {
        color = (color3f_t){ 0.72f, 0.74f, 0.74f };
    } else {
        color = (color3f_t){ 0.30f, 0.33f, 0.33f };
    }
    draw_stick_figure(x, y, 1.0f, color, 0.0f);
}

/**
 * Return pedestrian crossing endpoints for one direction.
 */
static void pedestrian_endpoints(direction_t dir, point2f_t *start, point2f_t *end)
{
    switch (dir) {
    case DIR_NORTH:
        *start = (point2f_t){ -0.24f, 0.31f };
        *end = (point2f_t){ 0.24f, 0.31f };
        break;
    case DIR_SOUTH:
        *start = (point2f_t){ 0.24f, -0.31f };
        *end = (point2f_t){ -0.24f, -0.31f };
        break;
    case DIR_EAST:
        *start = (point2f_t){ 0.31f, 0.24f };
        *end = (point2f_t){ 0.31f, -0.24f };
        break;
    case DIR_WEST:
        *start = (point2f_t){ -0.31f, -0.24f };
        *end = (point2f_t){ -0.31f, 0.24f };
        break;
    default:
        *start = (point2f_t){ 0.0f, 0.0f };
        *end = (point2f_t){ 0.0f, 0.0f };
        break;
    }
}

/**
 * Draw active pedestrians walking across a crosswalk.
 */
static void draw_active_pedestrians(direction_t dir)
{
    long long now = monotonic_ms();
    long long start_ms = vis_snapshot.pedestrian_walk_start_ms[dir];
    long long end_ms = vis_snapshot.pedestrian_walk_end_ms[dir];
    point2f_t start;
    point2f_t end;
    int i;

    if (!vis_snapshot.walk_active[dir] || end_ms <= start_ms) {
        return;
    }
    pedestrian_endpoints(dir, &start, &end);
    for (i = 0; i < 3; i++) {
        float base = (float)(now - start_ms) / (float)(end_ms - start_ms);
        float progress = clampf_local(base - (float)i * 0.08f, 0.0f, 1.0f);
        float x = start.x + (end.x - start.x) * progress;
        float y = start.y + (end.y - start.y) * progress;
        float elapsed_sec = (float)(now - start_ms) / 1000.0f;
        color3f_t color = (i % 2 == 0) ?
                           (color3f_t){ 0.30f, 1.0f, 0.48f } :
                           (color3f_t){ 1.0f, 1.0f, 1.0f };

        draw_stick_figure(x, y, 0.85f, color,
                          elapsed_sec * (float)vis_cfg.pedestrian_walk_speed * TWO_PI_F +
                          (float)i);
    }
}

/**
 * Draw waiting and active pedestrians around the intersection.
 */
static void draw_pedestrians(void)
{
    int d;

    draw_waiting_pedestrian(DIR_NORTH, 0.31f, 0.50f);
    draw_waiting_pedestrian(DIR_SOUTH, -0.31f, -0.50f);
    draw_waiting_pedestrian(DIR_EAST, 0.50f, -0.31f);
    draw_waiting_pedestrian(DIR_WEST, -0.50f, 0.31f);
    for (d = 0; d < DIR_COUNT; d++) {
        draw_active_pedestrians((direction_t)d);
    }
}

/**
 * Read the last configured event lines from the logger file.
 */
static void read_event_feed(void)
{
    FILE *fp;
    char line[EVENT_LINE_TEXT];
    int next = 0;
    int total = 0;
    int i;
    int keep = vis_cfg.event_feed_lines;

    fp = fopen(vis_cfg.log_file, "r");
    if (fp == NULL) {
        event_line_count = 0;
        return;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        line[strcspn(line, "\r\n")] = '\0';
        snprintf(event_lines[next], sizeof(event_lines[next]), "%s", line);
        next = (next + 1) % keep;
        total++;
    }
    fclose(fp);
    event_line_count = total < keep ? total : keep;
    if (total >= keep && next != 0) {
        char ordered[MAX_EVENT_LINES][EVENT_LINE_TEXT];

        for (i = 0; i < keep; i++) {
            snprintf(ordered[i], sizeof(ordered[i]), "%s", event_lines[(next + i) % keep]);
        }
        for (i = 0; i < keep; i++) {
            snprintf(event_lines[i], sizeof(event_lines[i]), "%s", ordered[i]);
        }
    }
}

/**
 * Draw current phase, countdown, demand, and event-feed text.
 */
static void draw_status_panel(void)
{
    char text[EVENT_LINE_TEXT];
    int i;
    float y;

    glColor3f(1.0f, 1.0f, 1.0f);
    snprintf(text, sizeof(text), "Phase: %s   Countdown: %d s",
             phase_name(vis_snapshot.active_phase), vis_snapshot.countdown_sec);
    draw_text(-0.94f, 0.92f, text, GLUT_BITMAP_HELVETICA_18);

    snprintf(text, sizeof(text), "Vehicles pending N:%d S:%d E:%d W:%d",
             vis_snapshot.pending_vehicles[DIR_NORTH], vis_snapshot.pending_vehicles[DIR_SOUTH],
             vis_snapshot.pending_vehicles[DIR_EAST], vis_snapshot.pending_vehicles[DIR_WEST]);
    draw_text(-0.94f, 0.86f, text, GLUT_BITMAP_HELVETICA_12);
    snprintf(text, sizeof(text), "Left-turn pending N:%d S:%d E:%d W:%d",
             vis_snapshot.pending_left_vehicles[DIR_NORTH], vis_snapshot.pending_left_vehicles[DIR_SOUTH],
             vis_snapshot.pending_left_vehicles[DIR_EAST], vis_snapshot.pending_left_vehicles[DIR_WEST]);
    draw_text(-0.94f, 0.81f, text, GLUT_BITMAP_HELVETICA_12);

    if (vis_snapshot.emergency_active) {
        int flash = (glutGet(GLUT_ELAPSED_TIME) / vis_cfg.emergency_flash_period_ms) % 2;

        if (flash) {
            glColor3f(1.0f, 0.12f, 0.08f);
        } else {
            glColor3f(0.12f, 0.35f, 1.0f);
        }
        snprintf(text, sizeof(text), "EMERGENCY PREEMPTION: %s",
                 direction_name(vis_snapshot.emergency_dir));
        draw_text(-0.30f, 0.72f, text, GLUT_BITMAP_HELVETICA_18);
    }

    glColor3f(0.90f, 0.92f, 0.88f);
    draw_text(0.35f, -0.58f, "Recent events", GLUT_BITMAP_HELVETICA_18);
    y = -0.64f;
    for (i = 0; i < event_line_count; i++) {
        draw_text(0.35f, y, event_lines[i], GLUT_BITMAP_8_BY_13);
        y -= 0.055f;
    }
}

/**
 * GLUT display callback.
 */
static void display_cb(void)
{
    glClear(GL_COLOR_BUFFER_BIT);
    glLineWidth(3.0f);
    draw_intersection();
    draw_vehicle_queues();
    draw_emergency_vehicle();
    draw_lights();
    draw_pedestrians();
    draw_status_panel();
    glutSwapBuffers();
}

/**
 * GLUT reshape callback.
 */
static void reshape_cb(int width, int height)
{
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluOrtho2D(-1.0, 1.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

/**
 * GLUT timer callback that polls shared memory through the semaphore-protected API.
 */
static void timer_cb(int value)
{
    (void)value;
    if (visualizer_stop || state_shutdown_requested(vis_ipc)) {
        exit(EXIT_SUCCESS);
    }
    state_snapshot(vis_ipc, &vis_snapshot);
    read_event_feed();
    glutPostRedisplay();
    glutTimerFunc((unsigned int)vis_cfg.visualizer_refresh_ms, timer_cb, 0);
}

/**
 * Run a headless visualizer loop when no X display is available.
 */
static int run_headless_visualizer(ipc_handles_t *ipc, const config_t *cfg)
{
    send_logf(ipc->msgid, LOG_WARN, "visualizer",
              "DISPLAY is not set; OpenGL window disabled, shared-state polling still running");
    while (!visualizer_stop && !state_shutdown_requested(ipc)) {
        state_snapshot(ipc, &vis_snapshot);
        sleep_ms(cfg->visualizer_refresh_ms);
    }
    return 0;
}

/**
 * Run the OpenGL/GLUT visualizer process.
 */
int run_visualizer(ipc_handles_t *ipc, const config_t *cfg)
{
    int argc = 1;
    char program[] = "visualizer";
    char *argv[] = { program, NULL };

    set_process_name("visualizer");
    install_visualizer_signals();
    vis_ipc = ipc;
    vis_cfg = *cfg;
    state_snapshot(vis_ipc, &vis_snapshot);
    send_logf(ipc->msgid, LOG_INFO, "visualizer", "visualizer process started");

    if (getenv("DISPLAY") == NULL) {
        return run_headless_visualizer(ipc, cfg);
    }

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(cfg->window_width, cfg->window_height);
    glutCreateWindow("Real-Time Traffic Light Control System");
    glClearColor(0.10f, 0.12f, 0.11f, 1.0f);
    glutDisplayFunc(display_cb);
    glutReshapeFunc(reshape_cb);
    glutTimerFunc((unsigned int)cfg->visualizer_refresh_ms, timer_cb, 0);
    glutMainLoop();
    return 0;
}
