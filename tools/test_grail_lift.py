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
lift_defines = '\n'.join(re.findall(r'#define GRAIL_(?:LIFT_|CMD_|SERVO)\w*\s+\d+', os_tasks))
gpio = (ROOT / 'Core/App/Include/robot_gpio_defines.h').read_text()
# The pins and levels only: the *_ENABLED flags are set by the test itself
switch_defines = '\n'.join(d for d in re.findall(r'#define\s+GRAIL_(?:TOP|SERVO_LIFT)_SWITCH_\w+\s+\w+', gpio)
                           if '_ENABLED' not in d)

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
#define GRAIL_TOP_SWITCH_ENABLED LIMIT_SWITCHES_ENABLED
#define GRAIL_SERVO_LIFT_SWITCH_ENABLED LIMIT_SWITCHES_ENABLED
#ifndef SERVOS_ON_PCA9685
#define SERVOS_ON_PCA9685 0
#endif
#define GRAIL_SERVOS_ON_PCA9685 SERVOS_ON_PCA9685
#define GRAIL_PCA9685_ADDR 0x40
volatile int PCA9685_InitStatus;
static int suspended;
static void vTaskSuspendAll(void) { assert(!suspended); suspended = 1; }
static int xTaskResumeAll(void) { assert(suspended); suspended = 0; return 0; }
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

/* Stepper 2: the position follows the goal at 20 steps/ms (a bit above the 19200 microsteps/s of the firmware)
   while enabled and running.
   phys is the real position (it does not change on SetZero), the switch is pressed at phys >= switch_phys */
static int32_t pos, goal, phys, switch_phys = 1 << 30, table_set_pos;
static int running, enabled, switch_stuck, zero_sets, stalled;   /* stalled: the motor does not turn */
static TickType_t ticks;
static void vTaskDelay(TickType_t t)
{
    for (TickType_t i = 0; i < t; ++i) {
        ++ticks;
        for (int k = 0; k < 20 && running && enabled && !stalled && pos != goal; ++k) {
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
    assert(a == 500 && b == 2500 && c == 180 && d <= 255);
    servo[s] = d;
    if (s == RC_SERVO_6) table_set_pos = pos;
    if (s != RC_SERVO_7) { snprintf(text, sizeof(text), "%s %u", s == RC_SERVO_5 ? "pick" : "table", (unsigned)d); add(text); }
}
static void servo_enable(enum rc_servo_e s) { (void)s; }
static const struct { void (*SetServoAngle)(enum rc_servo_e, uint32_t, uint32_t, uint32_t, uint32_t);
                      void (*Enable)(enum rc_servo_e); } RC_Servo = {servo_angle, servo_enable};
/* PCA9685 expansion board: the pick / table / lift channels are logged as PWM5 / 6 / 7, written only with the
   scheduler suspended */
enum pca9685_channel_e { PCA9685_CH0, PCA9685_CH1, PCA9685_CH2, PCA9685_CH3, PCA9685_CH4, PCA9685_CH5, PCA9685_CH6,
                         PCA9685_CH7, PCA9685_CH8, PCA9685_CH9, PCA9685_CH10, PCA9685_CH11, PCA9685_CH12,
                         PCA9685_CH13, PCA9685_CH14, PCA9685_CH15 };
static enum rc_servo_e pca_servo(enum pca9685_channel_e ch);   /* by the GRAIL_*_CH of the source, in the harness */
static int pca_absent, pca_inits;   /* the expansion board does not answer: -3 (NACK) */
static int pca_init(uint8_t addr, float hz, uint16_t min_us, uint16_t max_us, uint16_t range)
{ assert(suspended && addr == 0x40 && hz == 50.0f && min_us == 500 && max_us == 2500 && range == 180); pca_inits++;
  return pca_absent ? -3 : 0; }
/* The pulse ticks of 4096 at 50 Hz back to the angle on 500..2500 us = 0..180 deg */
static int pca_pwm(enum pca9685_channel_e ch, uint16_t on, uint16_t off)
{ assert(suspended && on == 0 && off < 4096); if (pca_absent) return -3;
  double pulse_us = off * 1e6 / (4096 * 50.0);
  servo_angle(pca_servo(ch), 500, 2500, 180, (uint32_t)((pulse_us - 500) * 180 / 2000 + 0.5)); return 0; }
static const struct { int (*Init)(uint8_t, float, uint16_t, uint16_t, uint16_t);
                      int (*SetPWM)(enum pca9685_channel_e, uint16_t, uint16_t); } PCA9685 = {pca_init, pca_pwm};
'''

harness = r'''
#if SERVOS_ON_PCA9685
static enum rc_servo_e pca_servo(enum pca9685_channel_e ch)
{
    assert(ch == GRAIL_PICK_SERVO_CH || ch == GRAIL_TABLE_SERVO_CH || ch == GRAIL_SERVO_LIFT_CH);
    return ch == GRAIL_PICK_SERVO_CH ? RC_SERVO_5 : ch == GRAIL_TABLE_SERVO_CH ? RC_SERVO_6 : RC_SERVO_7;
}
#else
static enum rc_servo_e pca_servo(enum pca9685_channel_e ch) { (void)ch; assert(0); return RC_SERVO_5; }
#endif
#define MM (GRAIL_MM_TO_STEPS)
static void reset_sim(int32_t start_phys, int32_t sw)
{
    pos = goal = 0; phys = start_phys; switch_phys = sw; running = enabled = switch_stuck = zero_sets = stalled = 0;
    grail_lift_homed = 0; ticks = 0; servo_switch_angle = 1000; servo_switch_stuck = 0; log_text[0] = 0;
}

int main(void) {
    char expected[256];
#if GRAIL_LIFT_FROM_START
    /* No stepper homing: the power-on height is the middle (position 0), the travel is the bottom..top heights */
    reset_sim(0, 1 << 30);
    servo_lift_top_angle = SERVO_LIFT_TOP_ANGLE; servo_lift_homed = 1; grail_lift_homed = 1;
    assert(PlaceGrail() == 1 && grail_place_step == 6);
    /* pick open, table up, down to the bottom, grab, lift by 100 mm with the table down on the way, release */
    snprintf(expected, sizeof(expected), "pick %d;table %d;stepper %d;pick %d;stepper %d;table %d;pick %d;",
             GRAIL_PICK_OPEN_ANGLE, GRAIL_TABLE_UNDER_ANGLE, (GRAIL_LIFT_BOTTOM_MM - GRAIL_LIFT_MIDDLE_MM) * MM,
             GRAIL_PICK_CLOSED_ANGLE, (GRAIL_LIFT_BOTTOM_MM + PLACE_RAISE_MM - GRAIL_LIFT_MIDDLE_MM) * MM,
             GRAIL_TABLE_AWAY_ANGLE, GRAIL_PICK_OPEN_ANGLE);
    if (strcmp(log_text, expected)) printf("got      %s\nexpected %s\n", log_text, expected);
    assert(strcmp(log_text, expected) == 0 && servo[RC_SERVO_7] == SERVO_LIFT_TOP_ANGLE && zero_sets == 0);
    assert(pos == (GRAIL_LIFT_BOTTOM_MM + PLACE_RAISE_MM - GRAIL_LIFT_MIDDLE_MM) * MM);
    assert(table_set_pos >= 0 && table_set_pos < 3 && servo[RC_SERVO_6] == GRAIL_TABLE_AWAY_ANGLE);   /* at the middle */
    for (int i = 0; i < 8; ++i) MoveLift(GRAIL_LIFT_UP, 30);
    assert(pos == (GRAIL_LIFT_TOP_MM - GRAIL_LIFT_MIDDLE_MM) * MM);
    for (int i = 0; i < 8; ++i) MoveLift(GRAIL_LIFT_DOWN, 30);
    assert(pos == (GRAIL_LIFT_BOTTOM_MM - GRAIL_LIFT_MIDDLE_MM) * MM);

    /* The stepper does not turn at step 3: stopped there, the pick never closes */
    reset_sim(0, 1 << 30);
    grail_lift_homed = 1;   /* reset_sim clears it */
    stalled = 1;
    assert(PlaceGrail() == 0 && grail_place_step == 3);
    snprintf(expected, sizeof(expected), "pick %d", GRAIL_PICK_CLOSED_ANGLE);
    assert(!strstr(log_text, expected));
    printf("PASS (switches %d): stepper lift from the power-on middle, 165..310 mm, PLACE_GRAIL order, stop step\n",
           LIMIT_SWITCHES_ENABLED);
    return 0;
#endif
#if !LIMIT_SWITCHES_ENABLED
    /* No switches: no homing moves; as Task() does, both lifts are taken at their tops at power-on */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 0 && HomeServoLift() == 0 && log_text[0] == 0 && pos == 0);
    servo_lift_top_angle = SERVO_LIFT_TOP_ANGLE;
    servo_lift_homed = 1;
    grail_lift_homed = 1;
    assert(PlaceGrail() == 1 && pos == (PLACE_RAISE_MM - GRAIL_LIFT_TRAVEL_MM) * MM    /* the bottom, then up 100 */
           && servo[RC_SERVO_7] == SERVO_LIFT_TOP_ANGLE);
    for (int i = 0; i < 8; ++i) MoveLift(GRAIL_LIFT_UP, 10);
    assert(pos == 0);   /* never above the power-on top */
    puts("PASS: grail switches disabled: no homing, PLACE_GRAIL from the power-on tops, limits kept");
    return 0;
#endif
    /* Homing: up until the switch, position 0 there, the driver is off afterwards */
    reset_sim(0, 40 * MM);
    assert(HomeLift() == 1 && grail_lift_homed == 1);
    assert(pos == 0 && zero_sets == 1 && !enabled && phys >= 40 * MM && phys < 40 * MM + 25);

    /* Homed: down works, up stops at the switch (position 0), never above it */
    assert(MoveLift(GRAIL_LIFT_DOWN, 30) == 1 && pos == -30 * MM);
    assert(MoveLift(GRAIL_LIFT_UP, 10) == 1 && pos == -20 * MM);
    assert(MoveLift(GRAIL_LIFT_UP, 50) == 1 && pos <= 0 && pos > -25 && phys < 40 * MM + 25);   /* stops at the switch */
    {
        int32_t at_switch = pos;    /* already on the switch: never further up (refused, or already at 0) */
        MoveLift(GRAIL_LIFT_UP, 10);
        assert(pos == at_switch && phys < 40 * MM + 25);
    }

    /* Started on the switch: down by GRAIL_HOMING_CLEAR_MM first, then up to it */
    reset_sim(0, -2 * MM);
    assert(HomeLift() == 1 && pos == 0 && phys >= -2 * MM && phys < -2 * MM + 25);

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
    assert(PlaceGrail() == 1 && grail_place_step == 6);
    snprintf(expected, sizeof(expected), "pick %d;table %d;stepper %d;pick %d;stepper %d;table %d;pick %d;",
             GRAIL_PICK_OPEN_ANGLE, GRAIL_TABLE_UNDER_ANGLE, -GRAIL_LIFT_TRAVEL_MM * MM, GRAIL_PICK_CLOSED_ANGLE,
             (PLACE_RAISE_MM - GRAIL_LIFT_TRAVEL_MM) * MM, GRAIL_TABLE_AWAY_ANGLE, GRAIL_PICK_OPEN_ANGLE);
    if (strcmp(log_text, expected)) printf("got      %s\nexpected %s\n", log_text, expected);
    assert(strcmp(log_text, expected) == 0);
    assert(servo[RC_SERVO_7] == 120 && grail_lift_homed && !enabled);   /* the servo lift at its switch angle */
    assert(servo[RC_SERVO_5] == GRAIL_PICK_OPEN_ANGLE && servo[RC_SERVO_6] == GRAIL_TABLE_AWAY_ANGLE);

    /* The step 5 move: a stepper that does not turn fails it, the position stays at the bottom */
    reset_sim(0, 40 * MM);
    assert(HomeLift() == 1);
    assert(MoveLiftToHeight(GRAIL_LIFT_BOTTOM_MM) == 1 && pos == -GRAIL_LIFT_TRAVEL_MM * MM);
    stalled = 1;
    assert(MoveLiftByMm(PLACE_RAISE_MM) == 0 && pos == -GRAIL_LIFT_TRAVEL_MM * MM);
    stalled = 0;

    /* Travel limits: the stepper never below GRAIL_LIFT_TRAVEL_MM, the servo lift never above its switch angle */
    reset_sim(0, 40 * MM);
    servo_switch_angle = 120;
    assert(HomeLift() == 1 && HomeServoLift() == 1);
    for (int i = 0; i < 5; ++i)
        MoveLift(GRAIL_LIFT_DOWN, 50);
    assert(pos == -GRAIL_LIFT_TRAVEL_MM * MM);
    SetServoLift(SERVO_LIFT_MAX_ANGLE);
    assert(servo[RC_SERVO_7] == 120);

    /* Calibration (BOARD_GRAIL_SERVO_SET_ANGLE): any servo to any angle, the servo lift past its limit */
    uint8_t angles[GRAIL_SERVOS];
    log_text[0] = 0;
    assert(SetGrailServo(GRAIL_SERVO_PICK, 37) == 1 && strstr(log_text, "pick 37"));
    assert(SetGrailServo(GRAIL_SERVO_TABLE, 140) == 1 && strstr(log_text, "table 140"));
    assert(SetGrailServo(GRAIL_SERVO_LIFT, 175) == 1 && servo[RC_SERVO_7] == 175);
    assert(SetGrailServo(GRAIL_SERVO_LIFT + 1, 10) == 0);
    /* Past 180 deg: no limit, the pulse keeps growing */
    assert(SetGrailServo(GRAIL_SERVO_PICK, 250) == 1 && strstr(log_text, "pick 250"));
    assert(SetGrailServo(GRAIL_SERVO_PICK, 37) == 1);
    GrailServoAngles(angles);
    assert(angles[GRAIL_SERVO_PICK] == 37 && angles[GRAIL_SERVO_TABLE] == 140 && angles[GRAIL_SERVO_LIFT] == 175);
    assert(!suspended);

#if SERVOS_ON_PCA9685
    /* The expansion board powered after the start: no servo moves, then it is initialized again on a command */
    pca_absent = 1;
    assert(GrailPca9685Init() == -3 && PCA9685_InitStatus == -3);
    pca_inits = 0; log_text[0] = 0;
    SetGrailServo(GRAIL_SERVO_PICK, 50);
    assert(pca_inits == 1 && !strstr(log_text, "pick 50"));
    pca_absent = 0;
    SetGrailServo(GRAIL_SERVO_PICK, 60);
    assert(pca_inits == 2 && PCA9685_InitStatus == 0 && strstr(log_text, "pick 60"));
    SetGrailServo(GRAIL_SERVO_PICK, 70);
    assert(pca_inits == 2 && strstr(log_text, "pick 70"));
    /* A failed write: initialized again before the next one */
    pca_absent = 1;
    SetGrailServo(GRAIL_SERVO_TABLE, 20);
    assert(PCA9685_InitStatus != 0);
    pca_absent = 0;
    SetGrailServo(GRAIL_SERVO_TABLE, 30);
    assert(pca_inits == 3 && strstr(log_text, "table 30") && !suspended);
#endif

    printf("PASS (servos on %s): grail stepper and servo lift homing (clear, not found, stuck), travel limits; "
           "PLACE_GRAIL step order, refusals; servo calibration\n", SERVOS_ON_PCA9685 ? "PCA9685" : "PWM5/6/7");
}
'''

with tempfile.TemporaryDirectory(prefix='eurobot-grail-lift-') as tmp:
    folder = Path(tmp)
    for name in ('os_tasks.h', 'rc_servo.h', 'pca9685.h', 'stepper.h', 'robot_gpio_defines.h', 'stm32f4xx_ll_gpio.h'):
        (folder / name).write_text('')
    source = (ROOT / 'Core/OS_Tasks/grail_gripper_task.c').read_text()
    (folder / 'test.c').write_text(stubs + source + harness)
    binary = folder / 'test'
    # Both LIMIT_SWITCHES_ENABLED values: with the switches and without them (not connected yet)
    # and both servo outputs: the board PWM5/6/7 and the PCA9685 expansion board; the stepper lift homed by its
    # switch and (GRAIL_LIFT_FROM_START, for now) from the power-on height
    for switches in ('1', '0'):
        for pca in ('0', '1'):
            for from_start in ('0', '1'):
                subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra',
                                '-Wno-unused-function', '-Wno-unused-parameter', '-Wno-unused-const-variable',
                                f'-DLIMIT_SWITCHES_ENABLED={switches}', f'-DSERVOS_ON_PCA9685={pca}',
                                f'-DGRAIL_LIFT_FROM_START={from_start}',
                                '-I', str(folder), str(folder / 'test.c'), '-o', str(binary)], check=True)
                subprocess.run([str(binary)], check=True)
