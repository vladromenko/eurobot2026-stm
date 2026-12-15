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
start = source.index('#define BOX_VALVE_RELEASE_MS')
section = source[start:source.index('static void BoxGripperGetWall')]
section += '\n'.join(re.findall(r'static void (?:BoxGripperTurnO(?:n|ff)Pumps|PowerVacuum|PumpO(?:n|ff)|ValvesO(?:n|ff))\(.*?\n\}\n', source, re.S))
stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "spi_gpo_defines.h"
#include "terminal_cmd_table.h"
struct terminal_response_s { uint8_t cmd, data[32], data_length; } reply;
static uint32_t outputs, writes, valves_seen;
static uint32_t delayed_ms;
static void reset(uint32_t pins) { outputs &= ~pins; ++writes; }
static void set(uint32_t pins) { outputs |= pins; ++writes; }
struct spi_gpo_s { void (*SetOutputPin)(uint32_t); void (*ResetOutputPin)(uint32_t); };
static const struct spi_gpo_s spi = {set, reset};
static const struct hw { const struct spi_gpo_s* spi_gpo; } hw = {&spi};
static const struct hw* GetHwInstance(void) { return &hw; }
#define pdMS_TO_TICKS(ms) (ms)
static void vTaskDelay(uint32_t ticks) { delayed_ms += ticks; valves_seen = outputs; }
static void send(struct terminal_response_s* r) { reply = *r; }
static const struct { void (*SendResponse)(struct terminal_response_s*); } Terminal = {send};
'''
harness = r'''
int main(void) {
    const uint32_t pump[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
    const uint32_t valve[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
    for (uint8_t mask = 0; mask < 16; ++mask) {
        uint32_t pumps = 0, valves = 0;
        for (int i = 0; i < 4; ++i) if (mask & (1u << i)) { pumps |= pump[i]; valves |= valve[i]; }
        uint8_t data[] = {mask};

        /* On: selected pumps on, their valves off, every other output (L6474 resets) untouched */
        outputs = 0xFFFFFF & ~pumps;
        BoxGripperTurnOnPumps(data, 1);
        assert(outputs == ((0xFFFFFF & ~valves) | pumps));
        assert(reply.cmd == BOARD_BOX_GRIPPER_TURN_ON_PUMPS && reply.data_length == 1 && reply.data[0] == 1);

        /* Off: pumps off, their valves open while waiting, then closed */
        outputs = 0xFFFFFF & ~valves; delayed_ms = 0; valves_seen = 0;
        BoxGripperTurnOffPumps(data, 1);
        if (mask) {
            assert(delayed_ms == BOX_VALVE_RELEASE_MS);
            assert((valves_seen & valves) == valves && (valves_seen & pumps) == 0);
        }
        assert(outputs == (0xFFFFFF & ~valves & ~pumps));
        assert(reply.cmd == BOARD_BOX_GRIPPER_TURN_OFF_PUMPS && reply.data[0] == 1);
    }
    /* Malformed requests change nothing */
    uint8_t bad[] = {16, 1};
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
        on[group](bad, 1); assert(reply.data[0] == 0 && writes == before);
    }
    puts("PASS: box gripper pumps with valve vacuum release, debug pump/valve ON/OFF, 16 masks, malformed requests");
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
