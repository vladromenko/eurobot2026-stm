#include "odom_bench.h"
#include "odom_model.h"
#include "bus_device.h"
#include "hw_instance.h"
#include "os_tasks.h"
#include "mpu6050.h"
#include "terminal.h"
#include "terminal_cmd_table.h"
#include <math.h>
#include <string.h>

enum {
    INFO = 0x40, SNAPSHOT, WHEEL_STATE, STATS, CONFIG_GET, CONFIG_SET,
    ODOM_RESET, DRIVE_MODE, WHEEL_COMMAND, STOP, LOG_READ, TIMING, BUS_MODE, BODY_COMMAND, CLOCK, DRIVE_LIMIT
};
enum { OK, INVALID, BUSY, NO_SAMPLE, NOT_ARMED, UNSUPPORTED };
enum { DISABLED, COAST, ARMED };
enum { TICKS_ONLY, SEPARATE_TPM, COMBINED };
enum { WHEELS_VALID = 7, INTEGRATED = 8, BASELINED = 16, DISCONTINUITY = 32, DRIVE_ARMED = 64 };
#define RING_SIZE 512U
#define SEQUENCE_MASK 0xFFFFFFU
#define WATCHDOG_MS 250U
#define DEFAULT_WHEEL_TPM_LIMIT 9000000
#define MAX_WHEEL_TPM_LIMIT 30000000
#define STACK_WORDS 768

typedef struct {
    uint32_t stamp_ms;
    uint32_t tag; /* Low 24 bits sequence, high 8 bits flags. */
    int32_t ticks[3];
    OdomPose pose;
} Snapshot;
typedef char SnapshotMustFit[(sizeof(Snapshot) == 32) ? 1 : -1];

typedef struct {
    uint32_t cycles, integrated, errors[3], discontinuities, watchdogs;
    uint32_t period_us, duration_us, max_period_us, read_us[3], skew_us;
    uint32_t valid_at, last_cycle_us;
} Counters;

static const struct hw_instance_s *hw;
static StaticTask_t task_storage;
static StackType_t stack[STACK_WORDS];
static Snapshot history[RING_SIZE];
static Counters stats;
static uint32_t sequence;
static bool have_sample, have_reference, fault, have_cycle_time, have_valid;
static int32_t reference[3], read_tpm[3], target_tpm[3];
static uint32_t tpm_at;
static uint8_t tpm_mask, drive_mode, bus_mode;
static bool use_sync_write;
static uint32_t reference_ms, last_command_ms, armed_at, lease_ms;
static int32_t wheel_tpm_limit = DEFAULT_WHEEL_TPM_LIMIT;
static OdomConfig config;
static OdomPose pose, estimated_velocity;

static uint32_t Now(void) { return xTaskGetTickCount(); }
static uint8_t MotorId(unsigned i) { return hw->bus_devices[MAXON_MOTOR_1 + i].id; }
static const Snapshot *Latest(void) { return &history[sequence % RING_SIZE]; }

static void WriteTargets(const int32_t values[3], bool group)
{
    if (group) {
        uint8_t ids[] = {MotorId(0), MotorId(1), MotorId(2)};
        uint8_t bytes[12];
        memcpy(bytes, values, sizeof(bytes));
        hw->dynamixel_master->SyncWrite(USART6, ids, 3, MAXON_TPM, bytes, 4, NULL);
    } else {
        for (unsigned i = 0; i < 3; ++i)
            hw->maxon->Set_TPM(USART6, MotorId(i), values[i]);
    }
    memcpy(target_tpm, values, sizeof(target_tpm));
}

static void DisableDrive(void)
{
    const int32_t zero[3] = {0};
    drive_mode = DISABLED;
    WriteTargets(zero, false);
    for (unsigned i = 0; i < 3; ++i)
        hw->maxon->Disable(USART6, MotorId(i));
}

static void CheckLease(void)
{
    uint32_t now = Now();
    if (drive_mode == ARMED &&
        (now - last_command_ms >= WATCHDOG_MS || now - armed_at >= lease_ms ||
         now - stats.valid_at >= WATCHDOG_MS || fault)) {
        ++stats.watchdogs;
        DisableDrive();
    }
}

static bool ReadCombined(unsigned i, int32_t *ticks, int32_t *tpm)
{
    struct dynamixel_master_response_s reply = {0};
    hw->dynamixel_master->Read(USART6, MotorId(i), MAXON_TPM, 8, &reply);
    while (!reply.is_data_ready)
        taskYIELD();
    if (reply.bus_error || reply.device_error || reply.data_length != 8)
        return false;
    memcpy(tpm, reply.data, 4);
    memcpy(ticks, reply.data + 4, 4);
    return true;
}

static void Sample(void)
{
    uint32_t start = DWT->CYCCNT;
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    if (have_cycle_time) {
        stats.period_us = (start - stats.last_cycle_us) / cycles_per_us;
        if (stats.period_us > stats.max_period_us)
            stats.max_period_us = stats.period_us;
    }
    have_cycle_time = true;
    stats.last_cycle_us = start;
    Snapshot row = *Latest();
    uint8_t mask = 0;
    uint32_t first_reply = 0;
    if (bus_mode == COMBINED)
        tpm_mask = 0;
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t before = DWT->CYCCNT;
        bool valid = bus_mode == COMBINED ? ReadCombined(i, &row.ticks[i], &read_tpm[i])
                                          : !hw->maxon->GetTotalTicks(USART6, MotorId(i), &row.ticks[i]);
        uint32_t after = DWT->CYCCNT;
        stats.read_us[i] = (after - before) / cycles_per_us;
        if (i == 0)
            first_reply = after;
        if (i == 2)
            stats.skew_us = (after - first_reply) / cycles_per_us;
        if (valid)
            mask |= 1U << i;
        else
            ++stats.errors[i];
        CheckLease();
    }
    row.stamp_ms = Now();
    uint8_t flags = mask;
    if (bus_mode == COMBINED) {
        tpm_mask = mask;
        tpm_at = row.stamp_ms;
    }
    if (mask == WHEELS_VALID && !fault) {
        if (!have_reference) {
            flags |= BASELINED;
            have_reference = true;
        } else {
            int32_t delta[3];
            uint32_t dt = row.stamp_ms - reference_ms;
            for (unsigned i = 0; i < 3; ++i)
                delta[i] = OdomTickDelta(row.ticks[i], reference[i]);
            if (OdomDeltaPlausible(&config, delta, dt)) {
                OdomIntegrate(&config, delta, &pose);
                /* The plausibility gate bounds delta before multiplication. */
                for (unsigned i = 0; i < 3; ++i)
                    delta[i] = (int32_t)((int64_t)delta[i] * 60000 / dt);
                OdomVelocity(&config, delta, &estimated_velocity);
                ++stats.integrated;
                flags |= INTEGRATED;
            } else {
                fault = true;
                ++stats.discontinuities;
            }
        }
        if (!fault) {
            memcpy(reference, row.ticks, sizeof(reference));
            reference_ms = row.stamp_ms;
            stats.valid_at = row.stamp_ms;
            have_valid = true;
        }
    }
    CheckLease();
    if (fault)
        flags |= DISCONTINUITY;
    if (drive_mode == ARMED)
        flags |= DRIVE_ARMED;
    sequence = (sequence + 1U) & SEQUENCE_MASK;
    row.tag = sequence | ((uint32_t)flags << 24);
    row.pose = pose;
    history[sequence % RING_SIZE] = row;
    have_sample = true;
    ++stats.cycles;
    if (bus_mode == SEPARATE_TPM && stats.cycles % 5U == 0) {
        tpm_mask = 0;
        for (unsigned i = 0; i < 3; ++i) {
            if (!hw->maxon->Get_TPM(USART6, MotorId(i), &read_tpm[i]))
                tpm_mask |= 1U << i;
            CheckLease();
        }
        tpm_at = Now();
    }
    stats.duration_us = (DWT->CYCCNT - start) / cycles_per_us;
}

static uint8_t SetTargets(const int32_t targets[3])
{
    if (drive_mode != ARMED)
        return NOT_ARMED;
    for (unsigned i = 0; i < 3; ++i)
        if (targets[i] < -wheel_tpm_limit || targets[i] > wheel_tpm_limit)
            return INVALID;
    if (memcmp(targets, target_tpm, sizeof(target_tpm)) != 0)
        WriteTargets(targets, use_sync_write);
    last_command_ms = Now();
    return OK;
}

static uint8_t SetBody(const uint8_t *bytes)
{
    OdomPose velocity;
    int32_t values[3];
    memcpy(&velocity, bytes, sizeof(velocity));
    if (!(hypotf(velocity.x, velocity.y) <= 0.60001f && fabsf(velocity.yaw) <= 2.0f))
        return INVALID;
    OdomTargets(&config, &velocity, values);
    return SetTargets(values);
}

static uint8_t ResetPose(const uint8_t *bytes)
{
    OdomPose requested;
    memcpy(&requested, bytes, sizeof(requested));
    if (!(fabsf(requested.x) <= 100.0f && fabsf(requested.y) <= 100.0f &&
          fabsf(requested.yaw) <= 6.284f))
        return INVALID;
    if (drive_mode == ARMED)
        return BUSY;
    pose = requested;
    have_reference = false;
    have_valid = false;
    fault = false;
    return OK;
}

static uint8_t Drive(const uint8_t *bytes)
{
    uint32_t duration;
    memcpy(&duration, bytes + 1, 4);
    if (bytes[0] > ARMED || (bytes[0] == ARMED && (duration == 0 || duration > 600000)))
        return INVALID;
    if (bytes[0] != ARMED) {
        DisableDrive();
        drive_mode = bytes[0];
        return OK;
    }
    if (drive_mode == ARMED)
        return BUSY;
    if (!have_valid || fault || Now() - stats.valid_at > 30 ||
        ((Latest()->tag >> 24) & WHEELS_VALID) != WHEELS_VALID)
        return NO_SAMPLE;
    const int32_t zero[3] = {0};
    WriteTargets(zero, false);
    for (unsigned i = 0; i < 3; ++i)
        hw->maxon->Enable(USART6, MotorId(i));
    armed_at = last_command_ms = Now();
    lease_ms = duration;
    drive_mode = ARMED;
    return OK;
}

static void Payload(struct terminal_response_s *r, const void *data, uint8_t size)
{
    memcpy(r->data, data, size);
    r->data_length = size;
}

static void Handle(const struct terminal_request_s *q)
{
    struct terminal_response_s r = {.cmd = q->cmd, .data_length = 1, .data = {INVALID}};
    const uint8_t *data = q->data;
    unsigned len = q->data_length;
    switch (q->cmd) {
    case BOARD_PING:
        if (len == 0) r.data_length = 0;
        break;
    case INFO: {
        const uint8_t info[] = {'O', 'D', '2', '7', 1, 0, 100, 0, MotorId(0), MotorId(1), MotorId(2)};
        if (len == 0) Payload(&r, info, sizeof(info));
        break;
    }
    case SNAPSHOT:
    case LOG_READ: {
        uint32_t wanted = sequence;
        if (q->cmd == LOG_READ && len == 4) memcpy(&wanted, data, 4);
        else if (q->cmd != SNAPSHOT || len != 0) break;
        const Snapshot *record = &history[wanted % RING_SIZE];
        uint32_t age = (sequence - wanted) & SEQUENCE_MASK;
        if (wanted <= SEQUENCE_MASK && have_sample && age < RING_SIZE && age < stats.cycles &&
            (record->tag & SEQUENCE_MASK) == wanted)
            Payload(&r, record, sizeof(*record));
        else r.data[0] = NO_SAMPLE;
        break;
    }
    case CLOCK: {
        uint32_t now = Now();
        if (len == 0) Payload(&r, &now, sizeof(now));
        break;
    }
    case DRIVE_LIMIT: {
        if (len == 0) Payload(&r, &wheel_tpm_limit, sizeof(wheel_tpm_limit));
        else if (len == 4) {
            int32_t limit;
            memcpy(&limit, data, 4);
            if (drive_mode == ARMED) r.data[0] = BUSY;
            else if (limit >= 1000 && limit <= MAX_WHEEL_TPM_LIMIT) {
                wheel_tpm_limit = limit;
                r.data[0] = OK;
            }
        }
        break;
    }
    case STATS: {
        uint32_t values[] = {stats.cycles, stats.integrated, stats.errors[0], stats.errors[1],
                             stats.errors[2], stats.discontinuities, stats.watchdogs,
                             have_valid ? Now() - stats.valid_at : UINT32_MAX};
        if (len == 0) Payload(&r, values, sizeof(values));
        break;
    }
    case TIMING: {
        uint32_t values[] = {sequence, stats.period_us, stats.duration_us, stats.max_period_us,
                             stats.read_us[0], stats.read_us[1], stats.read_us[2], stats.skew_us};
        if (len == 0) Payload(&r, values, sizeof(values));
        break;
    }
    case WHEEL_STATE:
        if (len == 0) {
            memcpy(r.data, &tpm_at, 4);
            memcpy(r.data + 4, target_tpm, 12);
            memcpy(r.data + 16, read_tpm, 12);
            r.data[28] = tpm_mask;
            r.data[29] = drive_mode;
            r.data[30] = bus_mode;
            r.data[31] = use_sync_write;
            r.data_length = 32;
        }
        break;
    case CONFIG_GET:
        if (len == 0) {
            memcpy(r.data, config.meters_per_tick, 12);
            memcpy(r.data + 12, &config.arm_m, 4);
            r.data[16] = config.integrator;
            r.data_length = 17;
        }
        break;
    case CONFIG_SET:
        if (len == 17) {
            OdomConfig next;
            memcpy(next.meters_per_tick, data, 12);
            memcpy(&next.arm_m, data + 12, 4);
            next.integrator = data[16];
            if (drive_mode == ARMED) r.data[0] = BUSY;
            else if (OdomConfigValid(&next)) {
                config = next;
                have_reference = false;
                have_valid = false;
                r.data[0] = OK;
            }
        }
        break;
    case ODOM_RESET:
    case BOARD_SET_COORD:
        if (len == 12) {
            r.data[0] = ResetPose(data);
            if (q->cmd == BOARD_SET_COORD && r.data[0] == OK) r.data_length = 0;
        }
        break;
    case BOARD_GET_COORD:
        if (len == 0) Payload(&r, &pose, sizeof(pose));
        break;
    case BOARD_GET_SPEED:
        if (len == 0) {
            const OdomPose invalid = {NAN, NAN, NAN};
            Payload(&r, have_sample && (Latest()->tag >> 24 & INTEGRATED) ? &estimated_velocity : &invalid, 12);
        }
        break;
    case BOARD_SET_SPEED:
    case BODY_COMMAND:
        if (len == 12) {
            r.data[0] = SetBody(data);
            if (q->cmd == BOARD_SET_SPEED && r.data[0] == OK) r.data_length = 0;
        }
        break;
    case STOP:
        if (len == 0) {
            DisableDrive();
            r.data[0] = OK;
        }
        break;
    case DRIVE_MODE:
        if (len == 5) r.data[0] = Drive(data);
        break;
    case WHEEL_COMMAND:
        if (len == 5 && data[0] < 3) {
            int32_t values[3] = {0};
            memcpy(&values[data[0]], data + 1, 4);
            r.data[0] = SetTargets(values);
        }
        break;
    case BUS_MODE:
        if (len == 2 && data[0] <= COMBINED && data[1] <= 1) {
            if (drive_mode == ARMED) r.data[0] = BUSY;
            else {
                bus_mode = data[0];
                use_sync_write = data[1];
                tpm_mask = 0;
                r.data[0] = OK;
            }
        }
        break;
    case BOARD_GET_IMU:
        if (len == 0) {
            struct mpu6050_data_s imu;
            int8_t error;
            uint8_t address;
            r.data[0] = IMU_GetData(&imu);
            float values[] = {imu.ax, imu.ay, imu.az, imu.gx, imu.gy, imu.gz, imu.temp_c};
            memcpy(r.data + 1, values, sizeof(values));
            IMU_GetDiag(&error, &address);
            r.data[29] = (uint8_t)error;
            r.data[30] = address;
            r.data_length = 31;
        }
        break;
    case BOARD_GET_BATTERY_STATE:
        if (len == 0 && drive_mode != ARMED) {
            struct bms_battery_state_s battery = {0};
            const struct bus_device_s *dev = &hw->bus_devices[BMS_BOARD];
            if (!hw->bms->GetBatteryState(dev->usart, dev->id, &battery))
                Payload(&r, &battery, 18);
            else r.data[0] = NO_SAMPLE;
        } else if (len == 0) r.data[0] = BUSY;
        break;
    default:
        r.data[0] = UNSUPPORTED;
        break;
    }
    Terminal.SendResponse(&r);
}

static void Task(void *unused)
{
    (void)unused;
    hw = GetHwInstance();
    config = OdomBaseline;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DisableDrive();
    uint32_t last_sample = Now() - 10U;
    for (;;) {
        CheckLease();
        if (Now() - last_sample >= 10U) {
            last_sample = Now();
            Sample();
        }
        /* Bound command work per iteration so telemetry cannot starve sampling. */
        for (unsigned i = 0; i < 4; ++i) {
            struct terminal_request_s request;
            if (!Terminal.GetRequest(&request)) break;
            CheckLease();
            Handle(&request);
        }
        vTaskDelay(1);
    }
}

void OdomBenchStart(void)
{
    xTaskCreateStatic(Task, "OdomBench", STACK_WORDS, NULL, 1, stack, &task_storage);
}
