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
section = 'static void SetVacuumMask' + source.split('static void SetVacuumMask', 1)[1].split('static void SendImpellerResponse', 1)[0]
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
int main(void) {
    const uint32_t pump[4] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_7};
    const uint32_t valve[4] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_8};
    for (uint8_t group = 0; group < 2; ++group) {
        uint32_t all = 0;
        for (int i = 0; i < 4; ++i) all |= group ? valve[i] : pump[i];
        for (uint8_t id = 1; id <= 2; ++id) for (uint8_t mask = 0; mask < 16; ++mask) {
            uint32_t expected = 0;
            for (int i = 0; i < 4; ++i) if (mask & (1u << i)) expected |= group ? valve[i] : pump[i];
            uint8_t data[] = {id, mask};
            outputs = 0xFFFFFF;
            if (group) ToggleValves(data, 2); else TogglePumps(data, 2);
            assert(outputs == ((0xFFFFFF & ~all) | expected));
            assert(reply.cmd == (group ? BOARD_TOGGLE_VALVES : BOARD_TOGGLE_PUMPS));
            assert(reply.data_length == 1 && reply.data[0] == 1);
        }
    }
    uint8_t invalid[][3] = {{0, 7, 0}, {3, 7, 0}, {1, 16, 0}};
    for (int i = 0; i < 3; ++i) {
        uint32_t before = writes;
        TogglePumps(invalid[i], 2); assert(reply.data[0] == 0 && writes == before);
    }
    uint8_t valid[] = {1, 7, 0};
    for (int len = 0; len <= 3; ++len) if (len != 2) {
        uint32_t before = writes;
        ToggleValves(valid, len); assert(reply.data[0] == 0 && writes == before);
    }
    outputs = 0;
    PumpOn(0, 0);
    assert(outputs == (SPI_POWER_OUTPUT_1 | SPI_POWER_OUTPUT_3 | SPI_POWER_OUTPUT_5));
    assert(reply.cmd == BOARD_POWER_ON_PUMP && reply.data_length == 0);
    PumpOff(0, 0); assert(outputs == 0 && reply.cmd == BOARD_POWER_OFF_PUMP);
    puts("PASS: 64 masks/IDs, isolated pump/valve groups and L6474 reset bits, malformed requests, demo ON/OFF");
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
