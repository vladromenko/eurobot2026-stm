#!/usr/bin/env python3
"""Run the actual grail_gripper_task.c lift homings, moves and PLACE_GRAIL with simulated Stepper 2, servos and switches."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
lift_defines = '\n'.join(re.findall(r'#define GRAIL_(?:LIFT|CMD)_\w+\s+\d+', os_tasks))
gpio = (ROOT / 'Core/App/Include/robot_gpio_defines.h').read_text()
switch_defines = '\n'.join(re.findall(r'#define\s+GRAIL_(?:TOP|SERVO_LIFT)_SWITCH_\w+\s+\w+', gpio))

stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef uint32_t StackType_t;
typedef int StaticTask_t;
typedef uint32_t UBaseType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
struct os_task_base_s { void (*CreateTask)(UBaseType_t); TaskHandle_t (*GetTaskHandle)(void); };
static TaskHandle_t xTaskCreateStatic(void (*f)(void*), const char* n, uint32_t s, void* a, UBaseType_t p, StackType_t* b, StaticTask_t* t)
{ (void)f; (void)n; (void)s; (void)a; (void)p; (void)b; (void)t; return 0; }
''' + lift_defines + r'''
#ifndef LIMIT_SWITCHES_ENABLED
#define LIMIT_SWITCHES_ENABLED 1
#endif
#define GRAIL_SWITCHES_ENABLED LIMIT_SWITCHES_ENABLED
uint8_t GrailTopSwitchPressed(void);
uint8_t GrailServoLiftSwitchPressed(void);
uint8_t GrailServoLiftHomed(void);
#define GPIOC 3
#define GPIOD 4
#define GPIO8_PD0 1
#define GPIO6_PC11 2
''' + switch_defines + r'''
enum l6474h_motor_s { STEPPER_MOTOR_1, STEPPER_MOTOR_2 };
enum rc_servo_e { RC_SERVO_1, RC_SERVO_2, RC_SERVO_3, RC_SERVO_4, RC_SERVO_5, RC_SERVO_6, RC_SERVO_7, RC_SERVO_8 };

/* Stepper 2: the position follows the goal at 3 steps/ms while enabled and running.
   phys is the real position (it does not change on SetZero), the switch is pressed at phys >= switch_phys */
static int32_t pos, goal, phys, switch_phys = 1 << 30;
static int running, enabled, switch_stuck, zero_sets;
static TickType_t ticks;
static void vTaskDelay(TickType_t t)
{
    for (TickType_t i = 0; i < t; ++i) {
        ++ticks;
        for (int k = 0; k < 3 && running && enabled && pos != goal; ++k) {
            int32_t d = goal > pos ? 1 : -1;
            pos += d; phys += d;
        }
    }
}
static TickType_t xTaskGetTickCount(void) { return ticks; }
/* Servos: the commanded angle is reached at once. The servo lift switch is pressed at servo_switch_angle and above */
static uint32_t servo[8];
static int servo_switch_angle = 1000, servo_switch_stuck;
static char log_text[1024];
static void add(const char* text) { if (strlen(log_text) + strlen(text) + 2 < sizeof(log_text)) { strcat(log_text, text); strcat(log_text, ";"); } }
static uint32_t LL_GPIO_IsInputPinSet(int port, uint32_t pin)
{
    int pressed;
    if (port == GPIOC) {
        assert(pin == GPIO6_PC11);
        pressed = servo_switch_stuck || (int)servo[RC_SERVO_7] >= servo_switch_angle;
        return pressed ? GRAIL_SERVO_LIFT_SWITCH_PRESSED : !GRAIL_SERVO_LIFT_SWITCH_PRESSED;
    }
    assert(port == GPIOD && pin == GPIO8_PD0);
    pressed = switch_stuck || phys >= switch_phys;
    return pressed ? GRAIL_TOP_SWITCH_PRESSED : !GRAIL_TOP_SWITCH_PRESSED;
}
static void s_init(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); }
static int32_t s_get(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); return pos; }
static void s_zero(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); running = 0; pos = goal = 0; ++zero_sets; }
static void s_enable(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); enabled = 1; }
static void s_disable(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); enabled = 0; }
static void s_step(enum l6474h_motor_s m, int32_t target, uint32_t e, uint32_t w, uint32_t r)
{ char text[32]; assert(m == STEPPER_MOTOR_2); (void)e; (void)w; (void)r; goal = target; running = 1;
  snprintf(text, sizeof(text), "stepper %d", (int)target); add(text); }
static void s_stop(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); running = 0; goal = pos; }
static int locked, lock_refused;
static uint8_t s_trylock(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); if (lock_refused) return 0; locked = 1; return 1; }
static void s_unlock(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); locked = 0; }
static const struct {
    void (*Init)(enum l6474h_motor_s); int32_t (*GetPresentPosisition)(enum l6474h_motor_s);
    void (*SetZeroPosisition)(enum l6474h_motor_s); void (*Enable)(enum l6474h_motor_s);
    void (*Disable)(enum l6474h_motor_s); void (*StepToPosisition)(enum l6474h_motor_s, int32_t, uint32_t, uint32_t, uint32_t);
    void (*StopMotor)(enum l6474h_motor_s); uint8_t (*TryLock)(enum l6474h_motor_s); void (*Unlock)(enum l6474h_motor_s);
} Stepper = {s_init, s_get, s_zero, s_enable, s_disable, s_step, s_stop, s_trylock, s_unlock};
static void get_status(enum l6474h_motor_s m) { assert(m == STEPPER_MOTOR_2); }
static const struct { void (*GetStatus)(enum l6474h_motor_s); } L6474H = {get_status};
static void servo_angle(enum rc_servo_e s, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    char text[32];
    assert(s == RC_SERVO_5 || s == RC_SERVO_6 || s == RC_SERVO_7);
    assert(a == 500 && b == 2500 && c == 180 && d <= 180);
    servo[s] = d;
    if (s != RC_SERVO_7) { snprintf(text, sizeof(text), "%s %u", s == RC_SERVO_5 ? "pick" : "table", (unsigned)d); add(text); }
}
static void servo_enable(enum rc_servo_e s) { (void)s; }
static const struct { void (*SetServoAngle)(enum rc_servo_e, uint32_t, uint32_t, uint32_t, uint32_t);
                      void (*Enable)(enum rc_servo_e); } RC_Servo = {servo_angle, servo_enable};
'''

harness = r'''
#define MM (GRAIL_MM_TO_STEPS)
static void reset_sim(int32_t start_phys, int32_t sw)
{
    pos = goal = 0; phys = start_phys; switch_phys = sw; running = enabled = switch_stuck = zero_sets = 0;
    grail_lift_homed = 0; ticks = 0; servo_switch_angle = 1000; servo_switch_stuck = 0; log_text[0] = 0;
}

int main(void) {
#if !LIMIT_SWITCHES_ENABLED
    /* No switches: no homing moves; as Task() does, both lifts are taken at their tops at power-on */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 0 && HomeServoLift() == 0 && log_text[0] == 0 && pos == 0);
    servo_lift_top_angle = SERVO_LIFT_TOP_ANGLE;
    servo_lift_homed = 1;
    grail_lift_homed = 1;
    assert(PlaceGrail() == 1 && pos == 0 && servo[RC_SERVO_7] == SERVO_LIFT_TOP_ANGLE);
    assert(MoveLift(GRAIL_LIFT_UP, 10) == 1 && pos == 0);   /* never above the power-on top */
    puts("PASS: grail switches disabled: no homing, PLACE_GRAIL from the power-on tops, limits kept");
    return 0;
#endif
    /* Homing: up until the switch, position 0 there, the driver is off afterwards */
    reset_sim(0, 40 * MM);
    assert(HomeLift() == 1 && grail_lift_homed == 1);
    assert(pos == 0 && zero_sets == 1 && !enabled && phys >= 40 * MM && phys < 40 * MM + 5);

    /* Homed: down works, up stops at the switch (position 0), never above it */
    assert(MoveLift(GRAIL_LIFT_DOWN, 30) == 1 && pos == -30 * MM);
    assert(MoveLift(GRAIL_LIFT_UP, 10) == 1 && pos == -20 * MM);
    assert(MoveLift(GRAIL_LIFT_UP, 50) == 1 && pos <= 0 && pos > -5 && phys < 40 * MM + 5);   /* stops at the switch */
    assert(MoveLift(GRAIL_LIFT_UP, 10) == 0 && pos > -5);   /* already on the switch: refused */

    /* Started on the switch: down by GRAIL_HOMING_CLEAR_MM first, then up to it */
    reset_sim(0, -2 * MM);
    assert(HomeLift() == 1 && pos == 0 && phys >= -2 * MM && phys < -2 * MM + 5);

    /* No switch within GRAIL_HOMING_MAX_MM: not homed, zero not moved, moves stay relative */
    reset_sim(0, 1 << 30);
    assert(HomeLift() == 0 && grail_lift_homed == 0 && zero_sets == 0 && !enabled);
    assert(pos == GRAIL_HOMING_MAX_MM * MM);

    /* A stuck switch (or a wrong input level): never homes, never moves up */
    reset_sim(0, 1 << 30);
    switch_stuck = 1;
    assert(HomeLift() == 0 && grail_lift_homed == 0 && pos <= 0);
    assert(MoveLift(GRAIL_LIFT_UP, 10) == 0 && pos <= 0);

    /* Servo lift: from the bottom slowly up until its switch, that angle is the top */
    reset_sim(0, 1 << 30);
    servo_switch_angle = 120;
    assert(HomeServoLift() == 1 && servo_lift_homed && servo_lift_top_angle == 120 && servo[RC_SERVO_7] == 120);
    servo_switch_stuck = 1;
    assert(HomeServoLift() == 0 && !servo_lift_homed);
    servo_switch_stuck = 0; servo_switch_angle = 1000;
    assert(HomeServoLift() == 0 && !servo_lift_homed && servo[RC_SERVO_7] == SERVO_LIFT_MAX_ANGLE);

    /* PLACE_GRAIL refuses to move without both homings */
    reset_sim(0, 1 << 30);
    servo_lift_homed = 0;
    assert(PlaceGrail() == 0 && log_text[0] == 0);

    /* PLACE_GRAIL: the steps in order, the lifts end at the top, the grail is left on the table */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 1 && HomeServoLift() == 1);
    log_text[0] = 0;
    assert(PlaceGrail() == 1);
    char expected[256];
    snprintf(expected, sizeof(expected),
             "pick %d;stepper %d;pick %d;stepper %d;table %d;stepper %d;stepper %d;pick %d;stepper 0;",
             GRAIL_PICK_OPEN_ANGLE, -PLACE_BOTTOM_MM * MM, GRAIL_PICK_CLOSED_ANGLE, -PLACE_CARRY_MM * MM,
             GRAIL_TABLE_UNDER_ANGLE, GRAIL_HOMING_CLEAR_MM * MM, -PLACE_DROP_MM * MM, GRAIL_PICK_OPEN_ANGLE);
    if (strcmp(log_text, expected)) printf("got      %s\nexpected %s\n", log_text, expected);
    assert(strcmp(log_text, expected) == 0);
    assert(servo[RC_SERVO_7] == 120 && grail_lift_homed && phys >= 40 * MM - 5 && !enabled);
    assert(servo[RC_SERVO_5] == GRAIL_PICK_OPEN_ANGLE && servo[RC_SERVO_6] == GRAIL_TABLE_UNDER_ANGLE);

    /* Step 6 fails when the servo lift switch never closes: the grail is not put down */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 1 && HomeServoLift() == 1);
    servo_switch_angle = 1000;
    log_text[0] = 0;
    assert(PlaceGrail() == 0 && strstr(log_text, "table") && !strstr(strstr(log_text, "table"), "pick"));

    /* Travel limits: the stepper never below GRAIL_LIFT_TRAVEL_MM, the servo lift never above its switch angle */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 1 && HomeServoLift() == 1);
    for (int i = 0; i < 5; ++i)
        MoveLift(GRAIL_LIFT_DOWN, 50);
    assert(pos == -GRAIL_LIFT_TRAVEL_MM * MM);
    SetServoLift(SERVO_LIFT_MAX_ANGLE);
    assert(servo[RC_SERVO_7] == 120);

    puts("PASS: grail stepper and servo lift homing (clear, not found, stuck), travel limits; "
         "PLACE_GRAIL step order, refusals");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-grail-lift-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'rc_servo.h', 'stepper.h', 'robot_gpio_defines.h', 'stm32f4xx_ll_gpio.h'):
        (folder / name).write_text('')
    source = (ROOT / 'Core/OS_Tasks/grail_gripper_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    # Both LIMIT_SWITCHES_ENABLED values: with the switches and without them (not connected yet)
    for switches in ('1', '0'):
        subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function',
                        '-Wno-unused-parameter', f'-DLIMIT_SWITCHES_ENABLED={switches}', '-I', str(folder),
                        str(folder / 'test.c'), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
