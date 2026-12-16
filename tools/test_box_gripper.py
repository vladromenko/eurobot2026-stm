#!/usr/bin/env python3
"""Run the actual box_gripper_task.c box gripper sequences with a simulated stepper, odometry and outputs."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
gripper_defines = '\n'.join(re.findall(r'#define (?:GRIPPER_CMD|BOX)_\w+\s+\w+', os_tasks))
gripper_defines += '\n' + '\n'.join(re.findall(r'#define BOX_VALVES_(?:OPEN|CLOSE)\(.*?while \(0\)', os_tasks, re.S))

stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "spi_gpo_defines.h"
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef uint32_t StackType_t;
typedef int StaticTask_t;
typedef uint32_t UBaseType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
struct os_task_base_s { void (*CreateTask)(UBaseType_t); TaskHandle_t (*GetTaskHandle)(void); };
static TaskHandle_t xTaskCreateStatic(void (*f)(void*), const char* n, uint32_t s, void* a, UBaseType_t p, StackType_t* b, StaticTask_t* t)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)b; (void)t; return 0; }
''' + gripper_defines + r'''

/* Event log: every hardware call in order */
static char events[64][48];
static int n_events;
static void event(const char* fmt, int value)
{ assert(n_events < 64); snprintf(events[n_events++], sizeof(events[0]), fmt, value); }

/* Time and odometry: the base moves along x at the commanded speed */
static TickType_t ticks;
static float base_x, base_speed;
static int drive_blocked;
static TickType_t xTaskGetTickCount(void) { return ticks; }
static void stepper_advance(TickType_t t);
static void pinion_advance(TickType_t t);
static void vTaskDelay(TickType_t t) { ticks += t; if (!drive_blocked) base_x += base_speed * t / 1000.0f; stepper_advance(t); pinion_advance(t); }

struct speed_s { float dx, dy, dphi; };
struct coord_s { float x, y, phi; };
static void GetCoord(struct coord_s* c) { c->x = base_x; c->y = 0; c->phi = 0; }
static void SetSpeed(struct speed_s* s) { base_speed = s->dx; event("speed %d mm/s", (int)(s->dx * 1000 + (s->dx >= 0 ? 0.5f : -0.5f))); assert(s->dy == 0 && s->dphi == 0); }
static const struct { void (*GetCoord)(struct coord_s*); void (*SetSpeed)(struct speed_s*); } Odometry = {GetCoord, SetSpeed};

/* Stepper 1 moves STEPS_PER_MS toward its target while the time goes, unless it is blocked.
   phys is the real carriage position, the driver reports phys - zero */
enum l6474h_motor_s { STEPPER_MOTOR_1, STEPPER_MOTOR_2 };
#define STEPS_PER_MS 50
static int32_t phys, zero, target_phys;
static int locked, lock_refused, move_blocked;
static void stepper_advance(TickType_t t)
{
    int32_t step = (int32_t)t * STEPS_PER_MS;
    if (move_blocked) return;
    if (target_phys > phys) phys = (target_phys - phys > step) ? phys + step : target_phys;
    else if (target_phys < phys) phys = (phys - target_phys > step) ? phys - step : target_phys;
}
static void set_position(int32_t reported) { phys = target_phys = reported + zero; }
static void s_init(enum l6474h_motor_s m) { (void)m; }
static void s_zero(enum l6474h_motor_s m) { (void)m; zero = target_phys = phys; event("zero %d", 0); }
static void s_enable(enum l6474h_motor_s m) { (void)m; }
static void s_disable(enum l6474h_motor_s m) { (void)m; }
static void s_stop(enum l6474h_motor_s m) { (void)m; target_phys = phys; }
static int32_t s_pos(enum l6474h_motor_s m) { (void)m; return phys - zero; }
static void s_step(enum l6474h_motor_s m, int32_t target, uint32_t e, uint32_t w, uint32_t r)
{ (void)m; (void)e; (void)w; (void)r; event("stepper to %d", target); target_phys = target + zero; }
#define position (phys - zero)

/* Upper limit switch: pressed at or above switch_phys, or stuck.
   Rack switch: pressed while the pinion angle is at or below rack_switch_angle, or stuck */
static int32_t switch_phys = 1 << 30;
static int switch_stuck;
static int32_t pinion_now, pinion_goal, rack_switch_angle = -1000;
static int rack_switch_stuck;
#define BOX_GRIPPER_STEPPER_ENABLED 1   /* the moves are tested; the firmware may have them off */
#ifndef LIMIT_SWITCHES_ENABLED
#define LIMIT_SWITCHES_ENABLED 1
#endif
#define BOX_GRIPPER_TOP_SWITCH_ENABLED LIMIT_SWITCHES_ENABLED
#define BOX_GRIPPER_SLIDE_SWITCH_ENABLED LIMIT_SWITCHES_ENABLED
#define BOX_GRIPPER_TOP_SWITCH_GPIO_PORT 0
#define BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14 1
#define BOX_GRIPPER_TOP_SWITCH_PRESSED 0
#define BOX_GRIPPER_SLIDE_SWITCH_GPIO_PORT 0
#define BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1 2
#define BOX_GRIPPER_SLIDE_SWITCH_PRESSED 0
static uint32_t LL_GPIO_IsInputPinSet(int port, uint32_t pin)
{
    int pressed;
    (void)port;
    if (pin == BOX_GRIPPER_SLIDE_SWITCH_GPIO7_PD1)
        return !(rack_switch_stuck || pinion_now <= rack_switch_angle) == !BOX_GRIPPER_SLIDE_SWITCH_PRESSED;
    assert(pin == BOX_GRIPPER_TOP_SWITCH_GPIO28_PC14);
    pressed = switch_stuck || phys >= switch_phys;
    return !pressed == !BOX_GRIPPER_TOP_SWITCH_PRESSED;
}
#define Stepper stepper
static uint8_t s_trylock(enum l6474h_motor_s m) { (void)m; if (lock_refused) return 0; assert(!locked); locked = 1; return 1; }
static void s_unlock(enum l6474h_motor_s m) { (void)m; assert(locked); locked = 0; }
struct stepper_s {
  void (*Init)(enum l6474h_motor_s); void (*SetZeroPosisition)(enum l6474h_motor_s);
  void (*Enable)(enum l6474h_motor_s); void (*Disable)(enum l6474h_motor_s); void (*StopMotor)(enum l6474h_motor_s);
  int32_t (*GetPresentPosisition)(enum l6474h_motor_s);
  void (*StepToPosisition)(enum l6474h_motor_s, int32_t, uint32_t, uint32_t, uint32_t);
  uint8_t (*TryLock)(enum l6474h_motor_s); void (*Unlock)(enum l6474h_motor_s);
};
static const struct stepper_s stepper = {s_init, s_zero, s_enable, s_disable, s_stop, s_pos, s_step, s_trylock, s_unlock};
static void l_current(enum l6474h_motor_s m, float ma) { (void)m; (void)ma; }
static void l_status(enum l6474h_motor_s m) { (void)m; }
struct l6474h_s { void (*SetCurrentLimit_mA)(enum l6474h_motor_s, float); void (*GetStatus)(enum l6474h_motor_s); };
static const struct l6474h_s l6474h = {l_current, l_status};

/* Power outputs */
static uint32_t outputs;
static void out_set(uint32_t pins) { outputs |= pins; event("set 0x%x", (int)pins); }
static void out_reset(uint32_t pins) { outputs &= ~pins; event("reset 0x%x", (int)pins); }
struct spi_gpo_s { void (*SetOutputPin)(uint32_t); void (*ResetOutputPin)(uint32_t); };
static const struct spi_gpo_s spi_gpo = {out_set, out_reset};

/* Dynamixels: a goal angle is reached at once, except the pinion: PINION_DEG_PER_MS while the time goes */
typedef int USART_TypeDef;
enum bus_devices_e { GRIPPER_TOP, GRIPPER_BOTTOM, GRIPPER_CURSOR, GRIPPER_PINION, BUS_DEVICES_NUMBER };
struct bus_device_s { USART_TypeDef* usart; uint8_t id; };
static const struct bus_device_s bus_devices[BUS_DEVICES_NUMBER] = {{0, 103}, {0, 102}, {0, 13}, {0, 106}};
static uint16_t dxl_angle[256];
static int dxl_calls, pinion_read_error;
static void d_speed(USART_TypeDef* u, uint8_t id, int16_t s) { (void)u; (void)id; (void)s; ++dxl_calls; }
static void d_torque(USART_TypeDef* u, uint8_t id) { (void)u; (void)id; ++dxl_calls; }
#define PINION_DEG_PER_MS 1
static void pinion_advance(TickType_t t)
{
    int32_t step = (int32_t)t * PINION_DEG_PER_MS;
    if (pinion_goal > pinion_now) pinion_now = (pinion_goal - pinion_now > step) ? pinion_now + step : pinion_goal;
    else pinion_now = (pinion_now - pinion_goal > step) ? pinion_now - step : pinion_goal;
}
static void d_angle(USART_TypeDef* u, uint8_t id, uint16_t a)
{ (void)u; ++dxl_calls; dxl_angle[id] = a; if (id == 106) pinion_goal = a; event(id == 13 ? "cursor %d" : "pinion %d", a); }
static uint8_t d_get(USART_TypeDef* u, uint8_t id, uint16_t* a)
{ (void)u; ++dxl_calls; *a = id == 106 ? (uint16_t)pinion_now : dxl_angle[id]; return id == 106 && pinion_read_error; }
struct dynamixel_ax_s {
  void (*SetMovingSpeed)(USART_TypeDef*, uint8_t, int16_t); void (*TorqueEnable)(USART_TypeDef*, uint8_t);
  void (*SetAngle)(USART_TypeDef*, uint8_t, uint16_t); uint8_t (*GetAngle)(USART_TypeDef*, uint8_t, uint16_t*);
};
static const struct dynamixel_ax_s ax = {d_speed, d_torque, d_angle, d_get};

struct hw_instance_s {
  const struct dynamixel_ax_s* dynamixel_ax; const struct bus_device_s* bus_devices;
  const struct stepper_s* stepper; const struct l6474h_s* l6474h; const struct spi_gpo_s* spi_gpo;
};
static const struct hw_instance_s hw = {&ax, bus_devices, &stepper, &l6474h, &spi_gpo};
static const struct hw_instance_s* GetHwInstance(void) { return &hw; }
'''

harness = r'''
static void reset_sim(void)
{ n_events = 0; ticks = 0; base_x = 0; base_speed = 0; phys = zero = target_phys = 0; outputs = 0;
  switch_phys = 1 << 30; switch_stuck = 0;
  pinion_now = pinion_goal = PINION_START_ANGLE; rack_switch_angle = -1000; rack_switch_stuck = 0;
  pinion_middle_angle = PINION_START_ANGLE; rack_homed = 0;
  locked = lock_refused = move_blocked = drive_blocked = 0; dxl_calls = pinion_read_error = 0; }

#define H(mm) (((mm) - BOX_GRIPPER_TOP_MM) * VERTICAL_MM_TO_STEPS)   /* steps of a height above the floor */

static int find(const char* text, int from)
{ for (int i = from; i < n_events; ++i) if (!strcmp(events[i], text)) return i; return -1; }

int main(void) {
    const uint32_t pumps = SPI_POWER_OUTPUT_1 | SPI_POWER_OUTPUT_3 | SPI_POWER_OUTPUT_5;
    const uint32_t valves = SPI_POWER_OUTPUT_2 | SPI_POWER_OUTPUT_4 | SPI_POWER_OUTPUT_6;
    /* Valve polarity from os_tasks.h: the output event that opens / closes a valve and its output when closed */
#define OPEN_EVT (BOX_VALVES_NORMALLY_OPEN ? "reset 0x%x" : "set 0x%x")
#define CLOSE_EVT (BOX_VALVES_NORMALLY_OPEN ? "set 0x%x" : "reset 0x%x")
#define CLOSED(v) (BOX_VALVES_NORMALLY_OPEN ? (v) : 0u)
#define OPENED(v) (BOX_VALVES_NORMALLY_OPEN ? 0u : (v))
    char text[48];

#if !LIMIT_SWITCHES_ENABLED
    /* No switches: nothing drives towards one or is homed; the gripper is only rotated at the start */
    reset_sim();
    switch_phys = 3000;
    rack_switch_angle = 60;
    PrepareBeforeMatch(&hw);
    snprintf(text, sizeof(text), "cursor %d", CURSOR_HOR_ANGLE);
    assert(find(text, 0) >= 0 && find("zero 0", 0) < 0 && position == 0 && pinion_now == PINION_START_ANGLE);
    assert(BoxGripperHomed() == 0 && BoxGripperSlideHomed() == 0 && !locked);
    assert(HomeAndPark(&hw, 0) == 0 && HomeRack(&hw) == 0 && position == 0 && pinion_now == PINION_START_ANGLE);
    /* The inputs are still read, for ./start.sh --switches */
    switch_stuck = rack_switch_stuck = 1;
    assert(BoxGripperTopSwitchPressed() == 1 && BoxGripperSlideSwitchPressed() == 1);
    assert(HomeAndPark(&hw, 0) == 0 && HomeRack(&hw) == 0 && position == 0 && pinion_now == PINION_START_ANGLE);
    switch_stuck = rack_switch_stuck = 0;
    /* The travel limit holds without the switches too: the power-on position is the top */
    assert(MoveVerticalLocked(&hw, 400) == 1 && position == 0);
    puts("PASS: switches disabled: no homing (inputs still read), only the rotation at the start");
    return 0;
#endif

    /* Whole GET_WALL in order, starting above the boxes so step 1 really moves */
    reset_sim();
    set_position(H(BOX_GRIPPER_UP_MM + 7));
    outputs = OPENED(valves);
    assert(GetWall(&hw) == 1);
    snprintf(text, sizeof(text), "stepper to %d", H(WALL_PICK_HEIGHT_MM));
    int pick = find(text, 0);
    snprintf(text, sizeof(text), CLOSE_EVT, (int)valves);
    int closed = find(text, pick);
    snprintf(text, sizeof(text), "set 0x%x", (int)pumps);
    int pumped = find(text, closed);
    snprintf(text, sizeof(text), "speed %d mm/s", (int)(WALL_APPROACH_SPEED_MS * 1000 + 0.5f));
    int drive = find(text, pumped);
    int stop = find("speed 0 mm/s", drive);
    snprintf(text, sizeof(text), "stepper to %d", H(WALL_LIFT_HEIGHT_MM));
    int lift = find(text, stop);
    assert(pick >= 0 && closed > pick && pumped > closed && drive > pumped && stop > drive && lift > stop);
    assert(base_x >= WALL_APPROACH_M && base_x < WALL_APPROACH_M + 0.002f);   /* 5 cm, then stopped */
    assert(base_speed == 0 && (outputs & pumps) == pumps && (outputs & valves) == CLOSED(valves) && !locked);
    assert(position == H(WALL_LIFT_HEIGHT_MM) && dxl_calls == 0);
    TickType_t drive_ms = (TickType_t)(WALL_APPROACH_M / WALL_APPROACH_SPEED_MS * 1000);
    assert(ticks >= drive_ms + WALL_HOLD_MS);

    /* Step 1 fails (grail lift holds Stepper 1): nothing else happens */
    reset_sim();
    lock_refused = 1;
    assert(GetWall(&hw) == 0);
    assert(n_events == 0 && outputs == 0 && base_speed == 0);   /* nothing touched */

    /* Step 4 times out (the base does not move): the base is stopped, no lift */
    reset_sim();
    drive_blocked = 1;
    assert(GetWall(&hw) == 0);
    assert(base_speed == 0 && find("speed 0 mm/s", 0) >= 0 && ticks >= WALL_APPROACH_TIMEOUT_MS);
    snprintf(text, sizeof(text), "stepper to %d", H(WALL_LIFT_HEIGHT_MM));
    assert(WALL_LIFT_HEIGHT_MM == WALL_PICK_HEIGHT_MM || find(text, 0) < 0);
    assert((outputs & pumps) == pumps && !locked);

    /* Step 6 fails (the lift does not reach the height): answer 0, the lock is released */
    reset_sim();
    move_blocked = 1;
    set_position(H(WALL_PICK_HEIGHT_MM));
    assert(GetWall(&hw) == (WALL_LIFT_HEIGHT_MM == WALL_PICK_HEIGHT_MM));
    assert(!locked && base_speed == 0);

    /* PUT_WALL: height, pumps off, valves open, pause, 5 cm backward */
    reset_sim();
    set_position(H(BOX_GRIPPER_UP_MM + 7));
    outputs = pumps;
    assert(PutWall(&hw) == 1);
    snprintf(text, sizeof(text), "stepper to %d", H(WALL_PUT_HEIGHT_MM));
    int down = find(text, 0);
    snprintf(text, sizeof(text), "reset 0x%x", (int)pumps);
    int pumps_off = find(text, down);
    snprintf(text, sizeof(text), OPEN_EVT, (int)valves);
    int opened = find(text, pumps_off);
    snprintf(text, sizeof(text), "speed %d mm/s", -(int)(WALL_APPROACH_SPEED_MS * 1000 + 0.5f));
    int back = find(text, opened);
    int stopped = find("speed 0 mm/s", back);
    snprintf(text, sizeof(text), CLOSE_EVT, (int)valves);
    int closed_again = find(text, stopped);
    assert(down >= 0 && pumps_off > down && opened > pumps_off && back > opened && stopped > back && closed_again > stopped);
    assert(base_x <= -WALL_APPROACH_M && base_x > -WALL_APPROACH_M - 0.002f && base_speed == 0);
    assert((outputs & pumps) == 0 && (outputs & valves) == CLOSED(valves) && !locked);
    assert(ticks >= WALL_HOLD_MS + drive_ms);

    /* PUT_WALL, step 1 fails: the wall is not released */
    reset_sim();
    lock_refused = 1;
    outputs = pumps;
    assert(PutWall(&hw) == 0);
    assert(n_events == 0 && outputs == pumps && base_speed == 0);

    /* PUT_WALL, the base does not move: stopped, valves closed anyway, answer 0 */
    reset_sim();
    drive_blocked = 1;
    assert(PutWall(&hw) == 0);
    assert(base_speed == 0 && (outputs & valves) == CLOSED(valves) && !locked);


    /* BUILD_DOOR: the exact order of every hardware command */
    reset_sim();
    const int start_steps = H(BOX_GRIPPER_UP_MM);
    set_position(start_steps);
    outputs = pumps;
    dxl_angle[106] = PINION_START_ANGLE;
    assert(BuildDoor(&hw) == 1);
    char expected[64][48];
    int n = 0;
#define EXPECT(...) snprintf(expected[n++], sizeof(expected[0]), __VA_ARGS__)
    int slow = (int)(WALL_APPROACH_SPEED_MS * 1000 + 0.5f);
    EXPECT("cursor %d", CURSOR_VERT_ANGLE);                                     /* 1 */
    EXPECT("stepper to %d", H(BOX_GRIPPER_DOWN_MM));        /* 2 */
    EXPECT("reset 0x%x", (int)SPI_POWER_OUTPUT_5); EXPECT(OPEN_EVT, (int)SPI_POWER_OUTPUT_6);
    EXPECT(CLOSE_EVT, (int)SPI_POWER_OUTPUT_6);                                 /* 3 left: PO5/PO6 */
    EXPECT("stepper to %d", start_steps);                                       /* 4 */
    EXPECT("speed %d mm/s", -slow); EXPECT("speed 0 mm/s");                     /* 5 */
    EXPECT("pinion %d", PINION_START_ANGLE + (int)((float)DOOR_SLIDE_MM * PINION_MM_TO_DEG));  /* 6 */
    EXPECT("speed %d mm/s", slow); EXPECT("speed 0 mm/s");                      /* 7 */
    EXPECT("stepper to %d", H(BOX_GRIPPER_DOWN_MM));        /* 8 */
    EXPECT("reset 0x%x", (int)SPI_POWER_OUTPUT_3); EXPECT(OPEN_EVT, (int)SPI_POWER_OUTPUT_4);
    EXPECT(CLOSE_EVT, (int)SPI_POWER_OUTPUT_4);                                 /*   middle */
    EXPECT("stepper to %d", start_steps);                                       /* 9 */
    EXPECT("speed %d mm/s", -slow); EXPECT("speed 0 mm/s");                     /* 10 */
    EXPECT("cursor %d", CURSOR_HOR_ANGLE);                                      /* 11 */
    EXPECT("stepper to %d", H(DOOR_TOP_HEIGHT_MM));         /* 12 */
    EXPECT("speed %d mm/s", slow); EXPECT("speed 0 mm/s");                      /* 13 */
    EXPECT("stepper to %d", H(DOOR_TOP_PLACE_HEIGHT_MM));   /* 14 */
    EXPECT("reset 0x%x", (int)SPI_POWER_OUTPUT_1); EXPECT(OPEN_EVT, (int)SPI_POWER_OUTPUT_2);
    EXPECT(CLOSE_EVT, (int)SPI_POWER_OUTPUT_2);                                 /*    right: PO1/PO2 */
    EXPECT("speed %d mm/s", -slow); EXPECT("speed 0 mm/s");                     /* 15 */
    EXPECT("cursor %d", CURSOR_HOR_ANGLE);                                      /* 16 */
    EXPECT("stepper to %d", H(DOOR_END_HEIGHT_MM));
    for (int i = 0; i < n || i < n_events; ++i) {
        if (i >= n || i >= n_events || strcmp(events[i], expected[i])) {
            printf("step %d: got '%s', expected '%s'\n", i, i < n_events ? events[i] : "-", i < n ? expected[i] : "-");
            assert(0);
        }
    }
    assert(base_speed == 0 && base_x < -WALL_APPROACH_M + 0.006f && base_x > -WALL_APPROACH_M - 0.006f);
    assert((outputs & pumps) == 0 && (outputs & valves) == CLOSED(valves) && !locked);

    /* BUILD_DOOR started below the working height (boxes on the floor): up to BOX_GRIPPER_UP_MM first */
    reset_sim();
    set_position(H(BOX_GRIPPER_DOWN_MM));
    dxl_angle[106] = PINION_START_ANGLE;
    assert(BuildDoor(&hw) == 1);
    snprintf(text, sizeof(text), "stepper to %d", H(BOX_GRIPPER_UP_MM));
    assert(find(text, 0) == 0);
    snprintf(text, sizeof(text), "cursor %d", CURSOR_VERT_ANGLE);
    assert(find(text, 0) == 1);

    /* BUILD_DOOR: the rack cannot be read after step 5 - stop there, the base is stopped */
    reset_sim();
    set_position(start_steps);
    pinion_read_error = 1;
    assert(BuildDoor(&hw) == 0);
    assert(base_speed == 0 && find("pinion 0", 0) < 0 && !locked);
    snprintf(text, sizeof(text), "speed %d mm/s", slow);
    assert(find(text, 0) < 0);


    /* Homing: up to the switch, position 0 there, then down to the start height */
    reset_sim();
    switch_phys = 3000;
    assert(HomeAndPark(&hw, 0) == 1);
    int zeroed = find("zero 0", 0);
    assert(zeroed > 0 && strncmp(events[zeroed - 1], "stepper to ", 11) == 0 && atoi(events[zeroed - 1] + 11) > 0);
    assert(phys - zero == H(BOX_GRIPPER_START_MM) && target_phys == phys && !locked);
    assert(BoxGripperHomed() == 1 && BoxGripperHeightMm() == BOX_GRIPPER_START_MM);
    assert(zero >= switch_phys && zero < switch_phys + 2 * STEPS_PER_MS * 2);   /* stopped right at the switch */

    /* The switch is never reached: stops after HOMING_MAX_MM, not homed, no start height */
    reset_sim();
    assert(HomeAndPark(&hw, 0) == 0);
    assert(BoxGripperHomed() == 0 && find("zero 0", 0) < 0 && target_phys == phys && !locked);
    assert(phys <= HOMING_MAX_MM * VERTICAL_MM_TO_STEPS);

    /* Already pressed at the start: moves down HOMING_CLEAR_MM first, then homes */
    reset_sim();
    switch_phys = -10;
    assert(HomeAndPark(&hw, 0) == 1);
    snprintf(text, sizeof(text), "stepper to %d", -HOMING_CLEAR_MM * VERTICAL_MM_TO_STEPS);
    assert(find(text, 0) == 0 && BoxGripperHomed() == 1 && zero >= -10);

    /* A stuck switch (or a wrong input level): never homes, never moves up */
    reset_sim();
    switch_stuck = 1;
    assert(HomeAndPark(&hw, 0) == 0);
    assert(BoxGripperHomed() == 0 && find("zero 0", 0) < 0 && phys <= 0 && !locked);

    /* The grail lift holds Stepper 1 longer than HOMING_LOCK_WAIT_MS */
    reset_sim();
    switch_phys = 3000;
    lock_refused = 1;
    assert(HomeAndPark(&hw, 0) == 0 && n_events == 0 && ticks >= HOMING_LOCK_WAIT_MS);

    /* Before the match: valves closed, pumps off, homed, gripper horizontal at the top, then the start height */
    reset_sim();
    switch_phys = 3000;
    outputs = pumps | OPENED(valves);
    PrepareBeforeMatch(&hw);
    assert((outputs & pumps) == 0 && (outputs & valves) == CLOSED(valves));
    snprintf(text, sizeof(text), "cursor %d", CURSOR_HOR_ANGLE);
    assert(find(text, 0) >= 0 && !locked);
    assert(BoxGripperHomed() == 1 && phys - zero == H(BOX_GRIPPER_START_MM) && find(text, 0) > find("zero 0", 0));

    /* The switch never closes: not homed, the gripper is not rotated at an unknown height */
    reset_sim();
    PrepareBeforeMatch(&hw);
    assert(BoxGripperHomed() == 0 && find("zero 0", 0) < 0 && find(text, 0) < 0 && !locked);

    /* Rack: towards the switch side, stop on the switch, then RACK_LENGTH_MM / 2 away from it */
    const int32_t half = (int32_t)((float)(RACK_LENGTH_MM / 2) * PINION_MM_TO_DEG);
    const int32_t away = RACK_SWITCH_SIDE_ANGLE == 0 ? 1 : -1;
    assert(RACK_SWITCH_SIDE_ANGLE == 0);   /* the simulated switch is on the small angles */
    reset_sim();
    pinion_now = pinion_goal = 200;
    rack_switch_angle = 60;
    assert(HomeRack(&hw) == 1 && BoxGripperSlideHomed() == 1);
    assert(pinion_middle_angle >= 60 + away * half - 3 && pinion_middle_angle <= 60 + away * half);
    vTaskDelay(100);   /* the move is reported within ANGLE_TOLERANCE, the pinion gets there just after */
    assert(pinion_now == pinion_middle_angle);
    assert(SlideGripper(&hw, 10) == 1); vTaskDelay(100);
    assert(pinion_now == pinion_middle_angle + (int32_t)(10 * PINION_MM_TO_DEG));
    assert(SlideGripper(&hw, 0) == 1); vTaskDelay(100);
    assert(pinion_now == pinion_middle_angle);

    /* Started on the switch: away by RACK_HOMING_CLEAR_MM first */
    reset_sim();
    pinion_now = pinion_goal = 50;
    rack_switch_angle = 60;
    assert(HomeRack(&hw) == 1 && pinion_middle_angle <= 60 + half && pinion_middle_angle >= 60 + half - 3);

    /* No switch: the pinion stops where the timeout found it, not homed, the middle is unchanged */
    reset_sim();
    assert(HomeRack(&hw) == 0 && BoxGripperSlideHomed() == 0 && pinion_middle_angle == PINION_START_ANGLE);
    assert(pinion_goal == pinion_now);

    /* Stuck switch or a wrong input level: nothing is homed */
    reset_sim();
    rack_switch_stuck = 1;
    assert(HomeRack(&hw) == 0 && BoxGripperSlideHomed() == 0 && pinion_middle_angle == PINION_START_ANGLE);

    /* RACK_LENGTH_MM does not fit: the switch is found, the middle would be out of 0..300 */
    reset_sim();
    pinion_now = pinion_goal = 300;
    rack_switch_angle = 300 - half / 2;
    {
        int32_t middle = rack_switch_angle + half;
        if (middle > PINION_MAX_ANGLE)
            assert(HomeRack(&hw) == 0 && BoxGripperSlideHomed() == 0);
    }

    /* Before the match: the rack first (no Stepper 1 move before it), then the height */
    reset_sim();
    switch_phys = 3000;
    rack_switch_angle = 60;
    PrepareBeforeMatch(&hw);
    assert(BoxGripperSlideHomed() == 1 && BoxGripperHomed() == 1 && pinion_now == pinion_middle_angle);
    snprintf(text, sizeof(text), "pinion %d", (int)pinion_middle_angle);
    assert(find(text, 0) >= 0 && find(text, 0) < find("zero 0", 0));

    /* Travel limits: Stepper 1 within [-VERTICAL_TRAVEL_MM, 0] of the top, the rack within 0..300 deg */
    reset_sim();
    assert(MoveVerticalLocked(&hw, 400) == 1 && position == 0);
    assert(MoveVerticalTo(&hw, -1000000) == 1 && position == -VERTICAL_TRAVEL_MM * VERTICAL_MM_TO_STEPS);
    assert(MoveVerticalLocked(&hw, 0) == 1 && position == H(BOX_GRIPPER_DOWN_MM));   /* never below the boxes on the floor */
    /* The rack keeps only the pinion range 0..300 deg for now (the half-length limit is commented out) */
    assert(SlideGripper(&hw, 1000) == 1); vTaskDelay(400);
    assert(pinion_now == PINION_MAX_ANGLE);
    assert(SlideGripperBy(&hw, -1000) == 1); vTaskDelay(400);
    assert(pinion_now == 0);

    puts("PASS: GET_WALL, PUT_WALL, BUILD_DOOR step order; homing by the upper switch and the rack switch, "
         "start preparation, travel limits");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-box-gripper-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'dynamixel_ax.h', 'bus_device.h', 'hw_instance.h', 'stepper.h', 'l6474_drvr.h', 'odometry.h',
                 'robot_gpio_defines.h', 'stm32f4xx_ll_gpio.h'):
        (folder / name).write_text('')
    (folder / 'std_def.h').write_text('#include <stdint.h>\n')
    source = (ROOT / 'Core/OS_Tasks/box_gripper_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    # Both LIMIT_SWITCHES_ENABLED values: with the switches and without them (not connected yet)
    for switches in ('1', '0'):
        subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function',
                        '-Wno-unused-variable', '-Wno-unused-parameter', f'-DLIMIT_SWITCHES_ENABLED={switches}',
                        '-I', str(folder), '-I', str(ROOT / 'Core/BSP/Include'),
                        str(folder / 'test.c'), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
