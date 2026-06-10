# Real-Time Traffic Light Control System

Birzeit University, ENCS4330, Real-Time Applications & Embedded Systems.

## Assumptions

- Vehicle, pedestrian, and emergency rates in `config.txt` are Poisson arrivals per minute.
- `EMERGENCY_CLEAR_DURATION` is the configured time to hold the emergency-compatible green after preemption.
- If no X display is available, the `visualizer` child stays alive in headless polling mode and logs that the OpenGL window was disabled. On a Linux desktop with GLUT and `DISPLAY` set, it opens the intersection window.
- Parent terminal polling and shutdown grace periods are configurable as `PARENT_POLL_TIMEOUT_MS` and `SHUTDOWN_TIMEOUT_MS`.
- Vehicle queues are rendered from `pending_vehicles[]`, the same shared-memory counters used by the controller and status overlay.
- Each approach has two protected signal heads: `S/R` for straight-or-right movement and `L` for left-turn movement.

## File Structure

```text
.
|-- Makefile
|-- README.md
|-- config.txt
`-- src
    |-- config.c / config.h
    |-- ipc_common.c / ipc_common.h
    |-- types.h
    |-- main_controller.c
    |-- intersection_control.c
    |-- traffic_light.c
    |-- vehicle_detector.c
    |-- pedestrian_handler.c
    |-- emergency_handler.c
    |-- logger.c
    `-- visualizer.c
```

## Architecture

```text
                         +-------------------+
 stdin keys, signals ---> | main_controller   |
                          | creates IPC/forks |
                          +---------+---------+
                                    |
              +---------------------+----------------------+
              |                                            |
        SysV message queue                           SysV shared memory
              |                                            |
   +----------+---------+       +--------------------------+------+
   |                    |       |                                 |
+--v----------------+ +-v-------v-----------+        +------------v--+
| vehicle_detector  | | intersection_control|        | visualizer     |
| pedestrian_handler| | FSM and invariants  |        | OpenGL/GLUT    |
| emergency_handler | +----+-------+--------+        +---------------+
+-------------------+      |       |
                           |       | light commands / ACKs
                           |       |
                +----------v-------v----------------+
                | traffic_light_N/S/E/W processes   |
                +-----------------------------------+

Every process sends log messages to one queue; only logger writes events.log.
```

The executable is one linked program, but every role above runs in its own `fork()`ed Linux process. There are no threads.

## IPC Choices

- Shared memory, `shmget`/`shmat`: `system_state_t` stores the current lights, active phase, countdown, vehicle demand, pedestrian flags, and emergency flags. It is the right tool for low-latency state snapshots by the visualizer and controller.
- SysV semaphores, `semget`/`semop`: the shared state is divided into logical resources: lights, phase, demand, pedestrian flags, emergency flags, countdown, and system flags. Writers lock only the resource they modify; full snapshots lock all semaphores in ascending order to avoid deadlock.
- SysV message queues, `msgget`/`msgsnd`/`msgrcv`: asynchronous events use messages: vehicle arrivals, pedestrian requests, emergency requests, traffic-light commands, light ACKs, and log entries. `mtype` routes messages to the controller, each light, ACK collection, or the logger.
- Pipes/FIFOs are not used because the system needs typed many-to-one and one-to-many routing. SysV queues give that directly without per-child pipe management.

## Safety Invariants

Enforced in `src/intersection_control.c`:

- N/S green may coexist, E/W green may coexist, but N/S and E/W are never green together: checked by `safety_monitor()` after every acknowledged transition and loop iteration.
- Green to red must pass through yellow for `YELLOW_DURATION`: `note_ack_transition()` rejects direct green-to-red ACKs and verifies yellow elapsed time before red.
- Traffic-light processes also refuse direct `GREEN -> RED` commands: `traffic_light.c::apply_command()` logs `SAFETY_VIOLATION`, leaves the light unchanged, and sends no false RED ACK.
- All-red interval occurs between phase changes: `transition_to_pair()` publishes all-red and waits `ALL_RED_DURATION`; `enter_green_pair()` refuses green if the interval is short.
- Pedestrian WALK only while matching vehicle direction is red: `activate_pedestrians()` only enables WALK for the red pair, `clear_walks_for_pair()` clears conflicts before green, and `safety_monitor()` verifies it.
- Emergency preemption uses yellow, all-red, then compatible green: `serve_emergency()` calls the same safe `transition_to_pair()` path used by normal phase changes.
- Race freedom: all shared memory reads/writes use the semaphore helpers in `ipc_common.c`.
- Deadlock avoidance: multi-resource snapshots lock semaphores in ascending order and unlock in reverse.

If `safety_monitor()` finds a violation, it logs `SAFETY_VIOLATION` and sets the shared shutdown flag.

## Build and Run

Install GLUT/OpenGL development packages on Linux, for example:

```sh
sudo apt-get install build-essential freeglut3-dev mesa-common-dev libglu1-mesa-dev
```

Build:

```sh
make
```

Run:

```sh
make run CONFIG=config.txt
```

Debug build:

```sh
make debug
```

Clean:

```sh
make clean
```

Interactive keys:

```text
 n/s/e/w inject straight-or-right vehicle from North/South/East/West
 5/6/7/8 inject left-turn vehicle from North/South/East/West
N/S/E/W  inject pedestrian request for that crossing
1/2/3/4  inject emergency from North/South/East/West
q        graceful shutdown
```

## Logging

Only `logger` writes `events.log`. Format:

```text
[YYYY-MM-DD HH:MM:SS.mmm] [LEVEL] [SOURCE] message
```

Levels include `INFO`, `WARN`, `ERROR`, `TIMING_VIOLATION`, and `SAFETY_VIOLATION`.

## Changelog

- Enhanced OpenGL visualization: the visualizer now draws per-direction queued vehicles, queue overflow labels, zebra crosswalks, animated WALK pedestrians, and a red/blue flashing emergency vehicle that moves through the intersection during emergency preemption.
- Improved terminal input: the parent process uses non-canonical no-echo terminal mode for immediate single-key commands, restores terminal settings on exit/signals, prints `[INPUT]` feedback for valid and invalid keys, and injects events through the existing controller message queue while publishing the matching shared-memory visual state.
- Added visual tunables in `config.txt`: `MAX_VISIBLE_VEHICLES_PER_LANE`, `VEHICLE_DEPARTURE_INTERVAL_MS`, `EMERGENCY_FLASH_PERIOD_MS`, and `PEDESTRIAN_WALK_SPEED`.
- Added protected left-turn handling per the Project 2 clarification: every direction now has separate straight/right and left-turn lights, separate queues, separate detector rates, movement-specific traffic-light ACKs, and controller phases for N/S straight, N/S left, E/W straight, and E/W left.
- Hardened traffic-light command handling: direct `GREEN -> RED` commands are now refused without sleeping, without publishing RED, and without acknowledging a transition that did not legally occur.

## Test Plan

1. Build with `make debug` and confirm no `-Wall -Wextra -pedantic` warnings.
2. Run `ipcs` before startup, run the system, press `q`, then run `ipcs` again. The shared memory, semaphore set, and message queue keys must be gone.
3. Normal phase safety: run for several minutes and inspect `events.log`; transitions must be `GREEN -> YELLOW`, wait `YELLOW_DURATION`, `RED`, all-red, then opposite green. No `SAFETY_VIOLATION` should appear.
4. Conflicting greens: repeatedly inject `n`, `s`, `e`, and `w`; the visualizer and log should show only N/S or E/W green at once.
5. Pedestrian gating: inject `N` while N/S is green; WALK should remain pending until N is red. `safety_monitor()` logs and halts if WALK ever overlaps a non-red matching vehicle light.
6. All-red interval: compare log timestamps around phase changes. The interval between all directions becoming red and the next green should be at least `ALL_RED_DURATION`.
7. Emergency preemption: inject `1` during E/W green. E/W must go yellow, then all-red, then N/S green with the emergency banner. If the response exceeds `EMERGENCY_RESPONSE_DEADLINE`, a `TIMING_VIOLATION` is logged.
8. Pedestrian deadline: temporarily set `MAX_PEDESTRIAN_WAIT` low, inject pedestrian requests, and confirm a `TIMING_VIOLATION` appears if the wait exceeds the configured limit.
9. Signal cleanup: run the system and press `Ctrl-C`. Parent should request shutdown, reap children, and remove all IPC resources.
10. Headless robustness: run over SSH without `DISPLAY`; the visualizer logs a warning and the rest of the system continues.
11. Vehicle queue visualization: press `n`, `s`, `e`, and `w` several times while the matching direction is red. Colored vehicle rectangles should stack in each approach lane, show `+N more` beyond `MAX_VISIBLE_VEHICLES_PER_LANE`, and depart one at a time every `VEHICLE_DEPARTURE_INTERVAL_MS` while green.
12. Emergency vehicle animation: press `1`, `2`, `3`, or `4` during a conflicting green. A larger emergency vehicle should flash red/blue at `EMERGENCY_FLASH_PERIOD_MS`, show siren lights and an `EMERGENCY` label, move through the intersection, and disappear when emergency mode ends.
13. Pedestrian crossing animation: press `N`, `S`, `E`, or `W`. The waiting indicator should be gray while pending; once WALK is active, green/white stick figures should interpolate across the zebra crossing and disappear at the end of `PEDESTRIAN_CROSSING_DURATION`.
14. Keyboard feedback: test every valid key (`n/s/e/w`, `N/S/E/W`, `1/2/3/4`, `q`) and at least one invalid key. The terminal should immediately print the matching `[INPUT]` line without requiring Enter.
15. Protected left turns: inject `5`, `6`, `7`, and `8`; each should add a vehicle to the left-turn queue for N/S/E/W respectively. Verify the `L` signal for that axis turns green only during its protected left-turn phase, with yellow and all-red before changing to any other phase.
16. Movement-specific safety: during N/S left green, no E/W movement should be green and N/S straight/right should remain red. During E/W left green, no N/S movement should be green and E/W straight/right should remain red.
17. Unsafe command guard: temporarily inject or instrument a direct `GREEN -> RED` light command. The light process should log `SAFETY_VIOLATION`, keep the movement green, send no RED ACK, and let the controller recover through the normal yellow/all-red shutdown path.
