#ifndef BENCH_CONTROL_H
#define BENCH_CONTROL_H
#include <stdint.h>

/* One explicitly requested device at a time. No device is enabled by initialization. */
enum bench_device_e {
    BENCH_MAXON_1 = 1, BENCH_MAXON_2, BENCH_MAXON_3,
    BENCH_PUMP_1, BENCH_PUMP_2, BENCH_PUMP_3,
    BENCH_VALVE_1, BENCH_VALVE_2, BENCH_VALVE_3,
    BENCH_BLOWER, BENCH_CUP_PICK, BENCH_CUP_SHELF,
    BENCH_PUMP_LIFT, BENCH_CUP_LIFT, BENCH_CURSOR, BENCH_RACK,
    BENCH_BASE_FORWARD, BENCH_BASE_LEFT, BENCH_BASE_ROTATE,
    BENCH_MAGAZINE = 20
};
enum bench_phase_e { BENCH_IDLE, BENCH_QUEUED, BENCH_RUNNING, BENCH_DONE, BENCH_STOPPED, BENCH_FAULT, BENCH_STOPPING };
enum bench_result_e { BENCH_INVALID, BENCH_OK, BENCH_BUSY, BENCH_NOT_READY,
                      BENCH_BUS_ERROR, BENCH_TIMEOUT, BENCH_LINK_LOST, BENCH_CANCELLED };
struct bench_state_s {
    uint8_t ready, device, phase, result;
    int32_t value;
    uint16_t sequence;
};
uint8_t BenchSubmit(uint8_t device, int32_t value, uint16_t duration_ms);
/* Jog lease is renewed only by an actual key event, never by heartbeat. */
uint8_t BenchJog(uint8_t device, int32_t value);
void BenchHeartbeat(void);
void BenchStop(void);
void BenchGetState(struct bench_state_s* state);
uint8_t BenchSetOutputs(const uint8_t outputs[6]);
/* Read-only probe; Maxon falls back to speed READ when PING is unavailable. */
uint8_t BenchProbe(uint8_t bus, uint8_t id, uint8_t* bus_error);
uint8_t BenchRead(uint8_t device, int32_t* value, int32_t* extra);

/* Independent manual channels. Wheels use a key lease; mechanisms use heartbeat. */
struct control_state_s {
    uint8_t ready, last_device, result, stopping;
    uint32_t active, faults;
};
uint8_t ControlBusy(void);
uint8_t ControlSet(uint8_t device, int32_t value);
uint8_t ControlJog(uint8_t device, int32_t value);
uint8_t ControlDrive(int16_t forward, int16_t left, int16_t rotate);
uint8_t ControlStop(uint8_t device); /* 0 = all; 17..19 = wheel base. */
void ControlGetState(struct control_state_s* result);
#endif
