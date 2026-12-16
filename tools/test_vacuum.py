#!/usr/bin/env python3
"""Run the actual box gripper pump handlers with simulated SPI outputs; no hardware access."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / 'Core/App/terminal_cmd_handlers.c').read_text()
# Compile the pump constants, output tables and the pump handlers, with only their IO mocked.
start = source.index('static const uint32_t pump_outputs')
section = source[start:source.index('static void BoxGripperGetWall')]
section += '\n'.join(re.findall(r'static void (?:BoxGripperTurnO(?:n|ff)Pumps|PowerVacuum|PumpO(?:n|ff)|ValvesO(?:n|ff))\(.*?\n\}\n', source, re.S))
os_tasks = (ROOT / 'Core/OS_Tasks/Include/os_tasks.h').read_text()
box_defines = '\n'.join(re.findall(r'#define BOX_\w+\s+\w+', os_tasks))
box_defines += '\n' + '\n'.join(re.findall(r'#define BOX_VALVES_(?:OPEN|CLOSE)\(.*?while \(0\)', os_tasks, re.S))
stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "spi_gpo_defines.h"
#include "terminal_cmd_table.h"
''' + box_defines + r'''
struct terminal_response_s { uint8_t cmd, data[32], data_length; } reply;
static uint32_t outputs, writes;
static uint32_t op_pins[8]; static char op_kind[8]; static int ops;   /* order of the output writes */
static void reset(uint32_t pins) { outputs &= ~pins; ++writes; if (ops < 8) { op_pins[ops] = pins; op_kind[ops++] = 'r'; } }
static void set(uint32_t pins) { outputs |= pins; ++writes; if (ops < 8) { op_pins[ops] = pins; op_kind[ops++] = 's'; } }
static uint32_t delayed_ms, outputs_while_waiting;
#define pdMS_TO_TICKS(ms) (ms)
static void vTaskDelay(uint32_t ticks) { delayed_ms += ticks; outputs_while_waiting = outputs; }
struct spi_gpo_s { void (*SetOutputPin)(uint32_t); void (*ResetOutputPin)(uint32_t); };
static const struct spi_gpo_s spi = {set, reset};
static const struct hw { const struct spi_gpo_s* spi_gpo; } hw = {&spi};
static const struct hw* GetHwInstance(void) { return &hw; }
static void send(struct terminal_response_s* r) { reply = *r; }
static const struct { void (*SendResponse)(struct terminal_response_s*); } Terminal = {send};
'''
harness = r'''
int main(void) {
    const uint32_t pump[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
    const uint32_t valve[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
    /* Box gripper: three pumps, bit i = pump i from the left; the left pair is PO5/PO6, the right one PO1/PO2 */
    const int box_pair[3] = {2, 1, 0};
    for (uint8_t mask = 0; mask < 8; ++mask) {
        uint32_t pumps = 0, valves = 0;
        for (int i = 0; i < 3; ++i) if (mask & (1u << i)) { pumps |= pump[box_pair[i]]; valves |= valve[box_pair[i]]; }
        uint8_t data[] = {mask};

        /* Valve polarity from os_tasks.h: the output op that closes / opens a valve, the output bits when closed */
        const char close_op = BOX_VALVES_NORMALLY_OPEN ? 's' : 'r', open_op = BOX_VALVES_NORMALLY_OPEN ? 'r' : 's';
        const uint32_t closed = BOX_VALVES_NORMALLY_OPEN ? valves : 0, opened = valves & ~closed;

        /* On: valves closed first, then pumps on; every other output (L6474 resets, PO7/PO8) untouched */
        outputs = (0xFFFFFF & ~pumps & ~valves) | opened; ops = 0;
        BoxGripperTurnOnPumps(data, 1);
        assert(outputs == ((0xFFFFFF & ~valves) | closed | pumps));
        if (mask) assert(ops == 2 && op_kind[0] == close_op && op_pins[0] == valves && op_kind[1] == 's' && op_pins[1] == pumps);
        assert(reply.cmd == BOARD_BOX_GRIPPER_TURN_ON_PUMPS && reply.data_length == 1 && reply.data[0] == 1);

        /* Off: pumps off first, then valves open for BOX_VALVE_RELEASE_MS, then closed again */
        outputs = (0xFFFFFF & ~valves) | closed; ops = 0; delayed_ms = 0; outputs_while_waiting = 0;
        BoxGripperTurnOffPumps(data, 1);
        assert(outputs == ((0xFFFFFF & ~pumps & ~valves) | closed));
        if (mask) {
            assert(ops == 3 && op_kind[0] == 'r' && op_pins[0] == pumps && op_kind[1] == open_op && op_pins[1] == valves
                   && op_kind[2] == close_op && op_pins[2] == valves);
            assert(delayed_ms == BOX_VALVE_RELEASE_MS && (outputs_while_waiting & valves) == opened
                   && (outputs_while_waiting & pumps) == 0);
        }
        assert(reply.cmd == BOARD_BOX_GRIPPER_TURN_OFF_PUMPS && reply.data[0] == 1);
    }
    /* Malformed requests change nothing: the fourth pump does not exist on the box gripper */
    uint8_t bad[] = {8, 1};
    uint32_t before = writes;
    BoxGripperTurnOnPumps(bad, 1); assert(reply.data[0] == 0 && writes == before);
    BoxGripperTurnOffPumps(bad + 1, 0); assert(reply.data[0] == 0 && writes == before);
    BoxGripperTurnOnPumps(bad + 1, 2); assert(reply.data[0] == 0 && writes == before);

    /* Debug commands: pumps or valves alone, only the selected outputs change */
    typedef void (*handler_t)(uint8_t*, uint8_t);
    const handler_t on[2] = {PumpOn, ValvesOn}, off[2] = {PumpOff, ValvesOff};
    const uint8_t on_cmd[2] = {BOARD_POWER_ON_PUMPS, BOARD_POWER_ON_VALVES};
    const uint8_t off_cmd[2] = {BOARD_POWER_OFF_PUMPS, BOARD_POWER_OFF_VALVES};
    for (uint8_t group = 0; group < 2; ++group) {
        const uint32_t* pins = group ? valve : pump;
        for (uint8_t mask = 0; mask < 16; ++mask) {
            uint32_t selected = 0;
            for (int i = 0; i < 4; ++i) if (mask & (1u << i)) selected |= pins[i];
            uint8_t data[] = {mask};
            outputs = 0;
            on[group](data, 1);
            assert(outputs == selected && reply.cmd == on_cmd[group] && reply.data[0] == 1);
            outputs = 0xFFFFFF;
            off[group](data, 1);
            assert(outputs == (0xFFFFFF & ~selected) && reply.cmd == off_cmd[group] && reply.data[0] == 1);
        }
        outputs = 0;
        on[group](0, 0);
        assert(outputs == (pins[0] | pins[1] | pins[2]));
        outputs = 0xFFFFFF;
        off[group](0, 0);
        assert(outputs == (0xFFFFFF & ~(pins[0] | pins[1] | pins[2] | pins[3])));
        before = writes;
        uint8_t bad_debug[] = {16};   /* the debug commands have four outputs: 0..15 */
        on[group](bad_debug, 1); assert(reply.data[0] == 0 && writes == before);
    }
    puts("PASS: box gripper 3 pumps (normally open valves: closed before on, opened for 300 ms after off), debug pump/valve ON/OFF, malformed requests");
}
'''
with tempfile.TemporaryDirectory(prefix='eurobot-vacuum-') as tmp:
    folder = Path(tmp)
    (folder / 'std_def.h').write_text('#include <stdint.h>\n')
    (folder / 'test.c').write_text(stubs + section + harness)
    binary = folder / 'test'
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=c99', '-Wall', '-Wextra',
                    '-I', str(folder), '-I', str(ROOT / 'Core/BSP/Include'),
                    '-I', str(ROOT / 'Core/App/Include'), str(folder / 'test.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
