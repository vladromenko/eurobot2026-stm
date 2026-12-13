#!/usr/bin/env python3
"""Run actual vacuum handlers with simulated SPI outputs; no hardware access."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / 'Core/App/terminal_cmd_handlers.c').read_text()
# Compile the complete contiguous vacuum-handler section, with only its IO mocked.
section = 'static const uint32_t pump_outputs' + source.split('static const uint32_t pump_outputs', 1)[1].split('static void SendImpellerResponse', 1)[0]
stubs = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "spi_gpo_defines.h"
#include "terminal_cmd_table.h"
struct terminal_response_s { uint8_t cmd, data[32], data_length; } reply;
static uint32_t outputs, writes;
static void reset(uint32_t pins) { outputs &= ~pins; ++writes; }
static void set(uint32_t pins) { outputs |= pins; ++writes; }
static const struct spi { void (*SetOutputPin)(uint32_t); void (*ResetOutputPin)(uint32_t); } spi = {set, reset};
static const struct hw { const struct spi* spi_gpo; } hw = {&spi};
static const struct hw* GetHwInstance(void) { return &hw; }
static void send(struct terminal_response_s* r) { reply = *r; }
static const struct { void (*SendResponse)(struct terminal_response_s*); } Terminal = {send};
'''
harness = r'''
typedef void (*handler_t)(uint8_t*, uint8_t);
int main(void) {
    const uint32_t pump[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
    const uint32_t valve[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
    const handler_t on[2] = {PumpOn, ValvesOn}, off[2] = {PumpOff, ValvesOff};
    const uint8_t on_cmd[2] = {BOARD_POWER_ON_PUMPS, BOARD_POWER_ON_VALVES};
    const uint8_t off_cmd[2] = {BOARD_POWER_OFF_PUMPS, BOARD_POWER_OFF_VALVES};
    for (uint8_t group = 0; group < 2; ++group) {
        const uint32_t* pins = group ? valve : pump;
        for (uint8_t mask = 0; mask < 16; ++mask) {
            uint32_t selected = 0;
            for (int i = 0; i < 4; ++i) if (mask & (1u << i)) selected |= pins[i];
            uint8_t data[] = {mask};
            /* ON sets only the selected outputs, the rest (other group, L6474 resets) keep their state */
            outputs = 0;
            on[group](data, 1);
            assert(outputs == selected);
            assert(reply.cmd == on_cmd[group] && reply.data_length == 1 && reply.data[0] == 1);
            outputs = 0xFFFFFF;
            off[group](data, 1);
            assert(outputs == (0xFFFFFF & ~selected));
            assert(reply.cmd == off_cmd[group] && reply.data[0] == 1);
        }
        /* No data: ON - outputs 1-3 of the group, OFF - all four */
        outputs = 0;
        on[group](0, 0);
        assert(outputs == (pins[0] | pins[1] | pins[2]) && reply.data[0] == 1);
        outputs = 0xFFFFFF;
        off[group](0, 0);
        assert(outputs == (0xFFFFFF & ~(pins[0] | pins[1] | pins[2] | pins[3])) && reply.data[0] == 1);
        /* Malformed requests change nothing */
        uint8_t bad[] = {16, 1};
        uint32_t before = writes;
        on[group](bad, 1); assert(reply.data[0] == 0 && writes == before);
        off[group](bad + 1, 2); assert(reply.data[0] == 0 && writes == before);
    }
    puts("PASS: pump/valve ON/OFF for 16 masks each, defaults without data, malformed requests");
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
