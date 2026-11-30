#!/usr/bin/env python3
"""Exercise the real TIM9 impeller driver on the host; no hardware access."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'Core/Lib/impeller.c'
STUBS = r'''
#ifndef TEST_STUBS_H
#define TEST_STUBS_H
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
static uint32_t primask;
static uint32_t __get_PRIMASK(void) { return primask; }
static void __disable_irq(void) { primask = 1; }
static void __set_PRIMASK(uint32_t p) { primask = p; }
static const uint32_t SystemCoreClock = 168000000;
typedef struct { uint32_t psc, arr, cc, enabled; } Timer;
static Timer tim9;
#define TIM9 (&tim9)
#define LL_APB2_GRP1_PERIPH_TIM9 9
#define LL_TIM_CHANNEL_CH2 2
#define LL_TIM_OCMODE_PWM1 1
#define LL_GPIO_OUTPUT_PUSHPULL 0
#define LL_GPIO_PULL_NO 0
#define LL_GPIO_AF_3 3
#define LL_GPIO_MODE_ALTERNATE 2
#define IMPELLER_SPEED_GPIO_PORT 1
#define IMPELLER_SPEED_PWM8_PA3 8
static uint32_t alternate, pin_mode;
static void LL_APB2_GRP1_EnableClock(uint32_t x) { assert(x == 9); }
static void LL_TIM_SetPrescaler(Timer *t, uint32_t x) { t->psc = x; }
static void LL_TIM_SetAutoReload(Timer *t, uint32_t x) { t->arr = x; }
static void LL_TIM_OC_SetMode(Timer *t, uint32_t ch, uint32_t mode) { assert(t == TIM9 && ch == 2 && mode == 1); }
static void LL_TIM_OC_EnablePreload(Timer *t, uint32_t ch) { assert(t == TIM9 && ch == 2); }
static void LL_TIM_OC_SetCompareCH2(Timer *t, uint32_t x) { t->cc = x; }
static void LL_TIM_GenerateEvent_UPDATE(Timer *t) { assert(t == TIM9); }
static void LL_TIM_CC_EnableChannel(Timer *t, uint32_t ch) { assert(ch == 2); t->enabled = 1; }
static void LL_TIM_EnableCounter(Timer *t) { assert(t == TIM9 && t->cc == 0); }
static void LL_GPIO_SetPinOutputType(uint32_t p, uint32_t pin, uint32_t type) { assert(p == 1 && pin == 8 && type == 0); }
static void LL_GPIO_SetPinPull(uint32_t p, uint32_t pin, uint32_t pull) { assert(p == 1 && pin == 8 && pull == 0); }
static void LL_GPIO_SetAFPin_0_7(uint32_t p, uint32_t pin, uint32_t af) { assert(p == 1 && pin == 8); alternate = af; }
static void LL_GPIO_SetPinMode(uint32_t p, uint32_t pin, uint32_t mode) {
    assert(p == 1 && pin == 8 && TIM9->enabled && TIM9->cc == 0);
    pin_mode = mode;
}
#endif
'''
HARNESS = r'''
#include IMPELLER_SOURCE
int main(void) {
    Impeller.Init();
    assert(alternate == 3 && pin_mode == 2);
    assert(SystemCoreClock / (tim9.psc + 1) / (tim9.arr + 1) == 1000);
    assert(tim9.cc == 0 && Impeller.GetState() == 0);
    assert(Impeller.GetTargetDuty() == 75);
    Impeller.TurnOn(); Impeller.Update();
    assert(tim9.cc == 750 && Impeller.GetState() == 2);
    for (uint32_t pct = 0; pct <= 100; ++pct) {
        Impeller.SetDuty(pct); Impeller.Update();
        assert(tim9.cc == pct * 10 && Impeller.GetDuty() == pct);
        assert(primask == 0);
    }
    Impeller.SetDuty(255); Impeller.Update();
    assert(tim9.cc == 1000 && Impeller.GetTargetDuty() == 100);
    Impeller.TurnOff(); Impeller.Update();
    assert(tim9.cc == 0 && Impeller.GetDuty() == 0 && Impeller.GetState() == 0);
    Impeller.SetDuty(50); Impeller.Update(); assert(tim9.cc == 0);
    Impeller.TurnOn(); Impeller.TurnOff(); Impeller.Update(); assert(tim9.cc == 0);
    Impeller.TurnOn(); primask = 1; Impeller.Update();
    assert(tim9.cc == 500 && primask == 1);
    puts("PASS: 1 kHz PA3/AF3, low on init/OFF, 0..100%, clamping, latest command, IRQ restore");
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix='eurobot-impeller-') as tmp:
        folder = Path(tmp)
        for header in re.findall(r'^#include "([^"]+)"', SOURCE.read_text(), re.M) + ['std_def.h']:
            if header != 'impeller.h':
                (folder / header).write_text('#include "test_stubs.h"\n')
        (folder / 'test_stubs.h').write_text(STUBS)
        (folder / 'test.c').write_text(HARNESS)
        binary = folder / 'test'
        subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra',
                        '-I', str(folder), '-I', str(ROOT / 'Core/Lib/Include'),
                        f'-DIMPELLER_SOURCE="{SOURCE}"', str(folder / 'test.c'), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    main()
