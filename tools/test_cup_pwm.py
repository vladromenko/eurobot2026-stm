#!/usr/bin/env python3
"""Test cup toggles through the real RC-servo conversion with mocked PWM IO."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / 'Core/OS_Tasks/grail_gripper_task.c').read_text()
constants = '\n'.join(re.findall(r'^#define GRAIL_(?:PICK|SHELF|SERVO)_[^\n]+', source, re.M))
toggle = 'static void ToggleServo' + source.split('static void ToggleServo', 1)[1].split('\n}\n', 1)[0] + '\n}\n'
pwm_header = r'''
#ifndef PWM_STUB_H
#define PWM_STUB_H
#include <stdint.h>
enum pwm_group_e { PWM_GROUP_1234, PWM_GROUP_5678 };
enum pwm_output_e { P1, P2, P3, P4, P5, P6, P7, P8 };
struct pwm_s {
 uint32_t (*GetGroupTimAutoreload)(enum pwm_group_e);
 void (*SetOutput_CC)(enum pwm_output_e, uint32_t);
 void (*SetGroupFrequency)(enum pwm_group_e, uint32_t);
 void (*Enable)(enum pwm_output_e);
 void (*Disable)(enum pwm_output_e);
};
extern const struct pwm_s PWM;
#endif
'''
harness = r'''
#include <assert.h>
#include <stdio.h>
#include "pwm.h"
static uint32_t pulse[8] = {0};
static uint32_t arr(enum pwm_group_e group) { assert(group == PWM_GROUP_5678); return 19999; }
static void set(enum pwm_output_e out, uint32_t value) { assert(out == P5 || out == P6); pulse[out] = value; }
static void frequency(enum pwm_group_e group, uint32_t hz) { assert(group == PWM_GROUP_5678 && hz == 50); }
static void enable(enum pwm_output_e out) { assert(out == P5 || out == P6); }
const struct pwm_s PWM = {arr,set,frequency,enable,enable};
#include RC_SOURCE
'''
main = r'''
int main(void) {
 uint8_t pick = GRAIL_SERVO_START_ANGLE, shelf = GRAIL_SERVO_START_ANGLE;
 assert(GRAIL_PICK_SERVO_CH == RC_SERVO_5 && GRAIL_SHELF_SERVO_CH == RC_SERVO_6);
 ToggleServo(GRAIL_PICK_SERVO_CH,GRAIL_PICK_CLOSED_ANGLE,GRAIL_PICK_OPEN_ANGLE,&pick);
 assert(pulse[P5] == 2500 && pulse[P6] == 0);
 ToggleServo(GRAIL_SHELF_SERVO_CH,GRAIL_SHELF_CLOSED_ANGLE,GRAIL_SHELF_OPEN_ANGLE,&shelf);
 assert(pulse[P5] == 2500 && pulse[P6] == 2500);
 ToggleServo(GRAIL_PICK_SERVO_CH,GRAIL_PICK_CLOSED_ANGLE,GRAIL_PICK_OPEN_ANGLE,&pick);
 assert(pulse[P5] == 500 && pulse[P6] == 2500);
 ToggleServo(GRAIL_SHELF_SERVO_CH,GRAIL_SHELF_CLOSED_ANGLE,GRAIL_SHELF_OPEN_ANGLE,&shelf);
 assert(pulse[P5] == 500 && pulse[P6] == 500 && pulse[P8] == 0);
 puts("PASS: cup toggles PWM5/PWM6 independently, retained 500..2500 us, PWM8 untouched");
}
'''
with tempfile.TemporaryDirectory(prefix='eurobot-cup-') as tmp:
 folder = Path(tmp)
 (folder / 'pwm.h').write_text(pwm_header)
 (folder / 'std_def.h').write_text('#include <stdint.h>\n')
 for name in ['stm32f4xx_ll_tim.h','stm32f4xx_ll_gpio.h','board_gpio_defines.h']:
  (folder / name).write_text('')
 (folder / 'test.c').write_text(harness + constants + '\n' + toggle + main)
 binary = folder / 'test'
 subprocess.run([*shlex.split(os.environ.get('CC','cc')), '-std=c99','-Wall','-Wextra',
                 '-I',str(folder),'-I',str(ROOT / 'Core/Lib/Include'),
                 f'-DRC_SOURCE="{ROOT / "Core/Lib/rc_servo.c"}"',
                 str(folder / 'test.c'),'-o',str(binary)], check=True)
 subprocess.run([str(binary)], check=True)
