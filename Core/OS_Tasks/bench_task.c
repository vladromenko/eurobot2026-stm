/* Application-level bench control. BSP, interrupts and FreeRTOS are unchanged. */
#include "os_tasks.h"
#include "bench_control.h"
#include "hw_instance.h"
#include "robot_behavior_routine.h"
#include "impeller.h"
#include "odometry.h"
#include "spi_gpo_defines.h"
#include "board_gpio_defines.h"
#include "stm32f4xx_ll_gpio.h"

#define TASK_STACK_SIZE 768
#define BENCH_LEASE_MS 1000
#define BENCH_JOG_MS 180
static TaskHandle_t task_handle;
static StackType_t stack_buffer[TASK_STACK_SIZE];
static StaticTask_t task_buffer;
static volatile struct bench_state_s state;
static volatile int32_t request_value;
static volatile uint16_t request_duration;
static volatile TickType_t last_heartbeat;
static volatile uint8_t stop_requested;
static volatile uint8_t jog_mode;
static volatile TickType_t last_jog;
static TickType_t started, last_poll;
static int32_t target;
static uint8_t stepper_locked;
static enum l6474h_motor_s moving_motor;
static uint16_t servo_pulse[2];
extern uint32_t SPI_GPO_REG;
static uint32_t pump_pins[] = {SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_5};
static uint32_t valve_pins[] = {SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_4, SPI_POWER_OUTPUT_6};

static const uint32_t power_pins[20] = {
    SPI_POWER_OUTPUT_1, SPI_POWER_OUTPUT_2, SPI_POWER_OUTPUT_3, SPI_POWER_OUTPUT_4,
    SPI_POWER_OUTPUT_5, SPI_POWER_OUTPUT_6, SPI_POWER_OUTPUT_7, SPI_POWER_OUTPUT_8,
    SPI_POWER_OUTPUT_9, SPI_POWER_OUTPUT_10, SPI_POWER_OUTPUT_11, SPI_POWER_OUTPUT_12,
    SPI_POWER_OUTPUT_13, SPI_POWER_OUTPUT_14, SPI_POWER_OUTPUT_15, SPI_POWER_OUTPUT_16,
    SPI_POWER_OUTPUT_17, SPI_POWER_OUTPUT_18, SPI_POWER_OUTPUT_19, SPI_POWER_OUTPUT_20
};

uint8_t BenchSetOutputs(const uint8_t outputs[6])
{
    uint32_t used = 0;
    for (uint8_t i = 0; i < 6; ++i) {
        if (outputs[i] < 1 || outputs[i] > 20) return BENCH_INVALID;
        uint32_t bit = 1UL << (outputs[i] - 1);
        if (used & bit) return BENCH_INVALID;
        used |= bit;
    }
    taskENTER_CRITICAL();
    if (state.phase == BENCH_QUEUED || state.phase == BENCH_RUNNING || stop_requested) {
        taskEXIT_CRITICAL(); return BENCH_BUSY;
    }
    for (uint8_t i = 0; i < 3; ++i) {
        pump_pins[i] = power_pins[outputs[i] - 1];
        valve_pins[i] = power_pins[outputs[i + 3] - 1];
    }
    taskEXIT_CRITICAL();
    return BENCH_OK;
}

uint8_t BenchProbe(uint8_t bus, uint8_t id, uint8_t* bus_error)
{
    const struct hw_instance_s* hw = GetHwInstance();
    *bus_error = 0;
    if (id > 253 || (bus != 1 && bus != 2)) return BENCH_INVALID;
    if (bus == 1) *bus_error = hw->maxon->Ping(USART6, id);
    else *bus_error = hw->dynamixel_ax->Ping(USART3, id);
    return *bus_error ? BENCH_BUS_ERROR : BENCH_OK;
}

static uint8_t MaxonResponds(const struct hw_instance_s* hw, const struct bus_device_s* device)
{
    /* Some controller builds implement register READ but not standard PING. */
    if (!hw->maxon->Ping(device->usart, device->id)) return 1;
    int32_t speed = 0;
    return hw->maxon->Get_TPM(device->usart, device->id, &speed) == 0;
}

static uint8_t Valid(uint8_t device, int32_t value, uint16_t duration)
{
    if (duration != 0 && (duration < 100 || duration > 60000)) return 0;
    if (device >= BENCH_MAXON_1 && device <= BENCH_MAXON_3) return value >= -200000 && value <= 200000 && value != 0;
    if (device >= BENCH_PUMP_1 && device <= BENCH_VALVE_3) return value == 1;
    if (device == BENCH_BLOWER) return value >= 1 && value <= 100;
    if (device == BENCH_CUP_PICK || device == BENCH_CUP_SHELF) return value >= 500 && value <= 2500;
    if (device == BENCH_PUMP_LIFT || device == BENCH_CUP_LIFT) return value >= -40000 && value <= 40000 && value != 0;
    if (device == BENCH_CURSOR || device == BENCH_RACK) return value >= 0 && value <= 300;
    if (device == BENCH_BASE_FORWARD || device == BENCH_BASE_LEFT) return value >= -200 && value <= 200 && value != 0;
    if (device == BENCH_BASE_ROTATE) return value >= -500 && value <= 500 && value != 0;
    return 0;
}

uint8_t BenchSubmit(uint8_t device, int32_t value, uint16_t duration_ms)
{
    if (!Valid(device, value, duration_ms)) return BENCH_INVALID;
    taskENTER_CRITICAL();
    uint8_t result = !state.ready ? BENCH_NOT_READY :
        (state.phase == BENCH_QUEUED || state.phase == BENCH_RUNNING || stop_requested) ? BENCH_BUSY : BENCH_OK;
    if (result == BENCH_OK) {
        jog_mode = 0;
        state.device = device;
        state.value = value;
        state.result = BENCH_INVALID;
        state.sequence++;
        request_value = value;
        request_duration = duration_ms;
        last_heartbeat = xTaskGetTickCount();
        state.phase = BENCH_QUEUED;
    }
    taskEXIT_CRITICAL();
    return result;
}

uint8_t BenchJog(uint8_t device, int32_t value)
{
    if (!Valid(device, value, BENCH_JOG_MS)) return BENCH_INVALID;
    taskENTER_CRITICAL();
    uint8_t active = state.phase == BENCH_QUEUED || state.phase == BENCH_RUNNING;
    uint8_t result = !state.ready ? BENCH_NOT_READY :
        (stop_requested || (active && !jog_mode)) ? BENCH_BUSY : BENCH_OK;
    if (result == BENCH_OK) {
        last_jog = last_heartbeat = xTaskGetTickCount();
        jog_mode = 1;
        request_duration = BENCH_JOG_MS;
        /* Continuous speed/on-off outputs need no restart on identical key repeats.
           A relative stepper command is a new small target on every key event. */
        if (!(active && state.device == device && request_value == value &&
              device != BENCH_PUMP_LIFT && device != BENCH_CUP_LIFT)) {
            request_value = value;
            state.device = device;
            state.value = value;
            state.result = BENCH_INVALID;
            state.sequence++;
            state.phase = BENCH_QUEUED;
        }
    }
    taskEXIT_CRITICAL();
    return result;
}

void BenchHeartbeat(void) { last_heartbeat = xTaskGetTickCount(); }
void BenchStop(void)
{
    taskENTER_CRITICAL();
    state.phase = BENCH_STOPPING;
    stop_requested = 1;
    taskEXIT_CRITICAL();
}
void BenchGetState(struct bench_state_s* result)
{
    taskENTER_CRITICAL();
    *result = state;
    taskEXIT_CRITICAL();
}

static uint8_t Cancelled(void)
{
    return stop_requested || xTaskGetTickCount() - last_heartbeat >= pdMS_TO_TICKS(BENCH_LEASE_MS) ||
        (jog_mode && xTaskGetTickCount() - last_jog >= pdMS_TO_TICKS(BENCH_JOG_MS));
}

static void Finish(uint8_t phase, uint8_t result)
{
    StopAllActuators();
    servo_pulse[0] = servo_pulse[1] = 0;
    if (stepper_locked) {
        Stepper.Unlock(moving_motor);
        stepper_locked = 0;
    }
    taskENTER_CRITICAL();
    if (stop_requested) { phase = BENCH_STOPPED; result = BENCH_CANCELLED; }
    state.result = result;
    state.phase = phase;
    stop_requested = 0;
    jog_mode = 0;
    taskEXIT_CRITICAL();
}

uint8_t BenchRead(uint8_t device, int32_t* value, int32_t* extra)
{
    const struct hw_instance_s* hw = GetHwInstance();
    *value = *extra = 0;
    if (device >= BENCH_MAXON_1 && device <= BENCH_MAXON_3) {
        const struct bus_device_s* d = &hw->bus_devices[MAXON_MOTOR_1 + device - BENCH_MAXON_1];
        uint8_t error = hw->maxon->Get_TPM(d->usart, d->id, value);
        error |= hw->maxon->GetTotalTicks(d->usart, d->id, extra);
        return error ? BENCH_BUS_ERROR : BENCH_OK;
    }
    if (device >= BENCH_PUMP_1 && device <= BENCH_VALVE_3) {
        uint32_t pin = device <= BENCH_PUMP_3 ? pump_pins[device - BENCH_PUMP_1] : valve_pins[device - BENCH_VALVE_1];
        *value = !!(SPI_GPO_REG & pin);
        for (uint8_t i = 0; i < 20; ++i) if (power_pins[i] == pin) *extra = i + 1;
    }
    else if (device == BENCH_BLOWER) { *value = Impeller.GetDuty(); *extra = Impeller.GetState(); }
    else if (device == BENCH_CUP_PICK || device == BENCH_CUP_SHELF) {
        *value = servo_pulse[device - BENCH_CUP_PICK]; /* commanded PWM, no position sensor */
    }
    else if (device == BENCH_PUMP_LIFT || device == BENCH_CUP_LIFT) {
        *value = Stepper.GetPresentPosisition(device == BENCH_PUMP_LIFT ? STEPPER_MOTOR_1 : STEPPER_MOTOR_2);
    }
    else if (device == BENCH_CURSOR || device == BENCH_RACK) {
        const struct bus_device_s* d = &hw->bus_devices[device == BENCH_CURSOR ? GRIPPER_CURSOR : GRIPPER_PINION];
        uint16_t angle = 0;
        int16_t load = 0;
        uint8_t error = hw->dynamixel_ax->GetAngle(d->usart, d->id, &angle);
        error |= hw->dynamixel_ax->GetPresentLoad(d->usart, d->id, &load);
        *value = angle; *extra = load;
        return error ? BENCH_BUS_ERROR : BENCH_OK;
    }
    else if (device >= BENCH_BASE_FORWARD && device <= BENCH_BASE_ROTATE) {
        *value = state.phase == BENCH_RUNNING && state.device == device ? request_value : 0;
    }
    else return BENCH_INVALID;
    return BENCH_OK;
}

static void Start(void)
{
    const struct hw_instance_s* hw = GetHwInstance();
    uint8_t device = state.device;
    int32_t value = request_value;
    StopAllActuators();
    if (stepper_locked) { Stepper.Unlock(moving_motor); stepper_locked = 0; }
    if (Cancelled()) return;
    if (device <= BENCH_MAXON_3) {
        const struct bus_device_s* d = &hw->bus_devices[MAXON_MOTOR_1 + device - BENCH_MAXON_1];
        if (!MaxonResponds(hw, d)) { Finish(BENCH_FAULT, BENCH_BUS_ERROR); return; }
        if (Cancelled()) return;
        hw->maxon->Set_TPM(d->usart, d->id, 0);
        hw->maxon->Enable(d->usart, d->id);
        hw->maxon->Set_TPM(d->usart, d->id, value);
    }
    else if (device <= BENCH_PUMP_3) hw->spi_gpo->SetOutputPin(pump_pins[device - BENCH_PUMP_1]);
    else if (device <= BENCH_VALVE_3) hw->spi_gpo->SetOutputPin(valve_pins[device - BENCH_VALVE_1]);
    else if (device == BENCH_BLOWER) { Impeller.SetDuty((uint8_t)value); Impeller.TurnOn(); }
    else if (device == BENCH_CUP_PICK || device == BENCH_CUP_SHELF) {
        enum pwm_output_e output = device == BENCH_CUP_PICK ? PWM_OUTPUT_5 : PWM_OUTPUT_6;
        /* Set pulse before enabling the pin: no stale pulse on first command. */
        hw->pwm->SetOutput_CC(output, (uint32_t)value);
        hw->pwm->Enable(output);
        servo_pulse[device - BENCH_CUP_PICK] = (uint16_t)value;
    }
    else if (device == BENCH_PUMP_LIFT || device == BENCH_CUP_LIFT) {
        moving_motor = device == BENCH_PUMP_LIFT ? STEPPER_MOTOR_1 : STEPPER_MOTOR_2;
        if (!Stepper.TryLock(moving_motor)) { Finish(BENCH_FAULT, BENCH_BUSY); return; }
        stepper_locked = 1;
        Stepper.Init(moving_motor);
        if (device == BENCH_PUMP_LIFT) hw->l6474h->SetCurrentLimit_mA(moving_motor, value < 0 ? 320 : 1100);
        hw->l6474h->GetStatus(moving_motor);
        int64_t wide_target = (int64_t)Stepper.GetPresentPosisition(moving_motor) + value;
        if (wide_target < INT32_MIN || wide_target > INT32_MAX) { Finish(BENCH_FAULT, BENCH_INVALID); return; }
        target = (int32_t)wide_target;
        Stepper.Enable(moving_motor);
        Stepper.StepToPosisition(moving_motor, target, 32, device == BENCH_PUMP_LIFT ? 10 : 8, 300);
    }
    else if (device >= BENCH_BASE_FORWARD && device <= BENCH_BASE_ROTATE) {
        /* The base is one selected mechanism: all three omni wheels are needed. */
        for (enum bus_devices_e i = MAXON_MOTOR_1; i <= MAXON_MOTOR_3; ++i) {
            const struct bus_device_s* d = &hw->bus_devices[i];
            if (!MaxonResponds(hw, d)) { Finish(BENCH_FAULT, BENCH_BUS_ERROR); return; }
        }
        if (Cancelled()) return;
        struct speed_s speed = {0};
        if (device == BENCH_BASE_FORWARD) speed.dx = (float)value / 1000.0f;
        if (device == BENCH_BASE_LEFT) speed.dy = (float)value / 1000.0f;
        if (device == BENCH_BASE_ROTATE) speed.dphi = (float)value / 1000.0f;
        MaxonsEnable();
        Odometry.SetSpeed(&speed);
    }
    else {
        const struct bus_device_s* d = &hw->bus_devices[device == BENCH_CURSOR ? GRIPPER_CURSOR : GRIPPER_PINION];
        if (hw->dynamixel_ax->Ping(d->usart, d->id)) { Finish(BENCH_FAULT, BENCH_BUS_ERROR); return; }
        if (Cancelled()) return;
        hw->dynamixel_ax->SetMovingSpeed(d->usart, d->id, 150);
        hw->dynamixel_ax->SetAngle(d->usart, d->id, (uint16_t)value);
        hw->dynamixel_ax->TorqueEnable(d->usart, d->id);
    }
    started = last_poll = xTaskGetTickCount();
    state.phase = BENCH_RUNNING;
}

static void Update(void)
{
    if (stop_requested) { Finish(BENCH_STOPPED, BENCH_CANCELLED); return; }
    if (state.phase != BENCH_QUEUED && state.phase != BENCH_RUNNING) return;
    if (jog_mode && xTaskGetTickCount() - last_jog >= pdMS_TO_TICKS(BENCH_JOG_MS)) {
        Finish(BENCH_DONE, BENCH_OK); return;
    }
    if (Cancelled()) { Finish(BENCH_STOPPED, BENCH_LINK_LOST); return; }
    if (state.phase == BENCH_QUEUED) { Start(); return; }
    uint8_t device = state.device;
    if (device == BENCH_PUMP_LIFT || device == BENCH_CUP_LIFT) {
        state.value = Stepper.GetPresentPosisition(moving_motor);
        if (state.value == target) {
            if (request_duration != 0 || jog_mode) { Finish(BENCH_DONE, BENCH_OK); return; }
            state.result = BENCH_OK; /* Keep holding until STOP or heartbeat loss. */
        }
    }
    if ((device == BENCH_CURSOR || device == BENCH_RACK) &&
        xTaskGetTickCount() - last_poll >= pdMS_TO_TICKS(50)) {
        last_poll = xTaskGetTickCount();
        int32_t angle, load;
        uint8_t result = BenchRead(device, &angle, &load);
        if (result != BENCH_OK) { Finish(BENCH_FAULT, result); return; }
        state.value = angle;
        int32_t diff = angle - request_value;
        int32_t tolerance = jog_mode ? 1 : 3;
        if (diff >= -tolerance && diff <= tolerance) {
            if (request_duration != 0 || jog_mode) { Finish(BENCH_DONE, BENCH_OK); return; }
            state.result = BENCH_OK;
        }
    }
    if (!jog_mode && request_duration != 0 && xTaskGetTickCount() - started >= pdMS_TO_TICKS(request_duration)) {
        uint8_t position_move = device >= BENCH_PUMP_LIFT && device <= BENCH_RACK;
        Finish(position_move ? BENCH_FAULT : BENCH_DONE, position_move ? BENCH_TIMEOUT : BENCH_OK);
    }
}

static void Task(void* arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(100));
    StopAllActuators();
    Kinematics.MatrixInit(); /* Base control also works without OdometryTask in mechanism builds. */
    state.ready = 1;
    while (1) { Update(); vTaskDelay(pdMS_TO_TICKS(10)); }
}
static TaskHandle_t GetTaskHandle(void) { return task_handle; }
static void CreateTask(UBaseType_t priority)
{
    task_handle = xTaskCreateStatic(Task, "BenchTask", TASK_STACK_SIZE, NULL, priority, stack_buffer, &task_buffer);
}
const struct os_task_base_s BenchTask = {.CreateTask = CreateTask, .GetTaskHandle = GetTaskHandle};
