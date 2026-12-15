#include <assert.h>

#include "odom_bench.c"

static uint32_t fake_now;
static int32_t totals[3], written[3];
static uint8_t bad_mask, enabled;
static unsigned Index(uint8_t id) { return id == 34 ? 0 : id == 33 ? 1 : 2; }
static void Set(void *port, uint8_t id, int32_t value)
{
    (void)port;
    written[Index(id)] = value;
}
static uint8_t Get(void *port, uint8_t id, int32_t *value)
{
    (void)port;
    unsigned i = Index(id);
    DWT->CYCCNT += 16800;
    if (bad_mask & (1U << i)) return 1;
    *value = totals[i];
    return 0;
}
static void Enable(void *port, uint8_t id) { (void)port; enabled |= 1U << Index(id); }
static void Disable(void *port, uint8_t id) { (void)port; enabled &= ~(1U << Index(id)); }

static void Step(void)
{
    fake_now += 10;
    DWT->CYCCNT = fake_now * 168000U;
    Sample();
}
static uint8_t Flags(void) { return Latest()->tag >> 24; }

uint32_t xTaskGetTickCount(void) { return fake_now; }
struct regs dummy_dwt, dummy_debug;
uint32_t SystemCoreClock = 168000000U;

/* Peripheral entry points not used by this test. */
const struct hw_instance_s *GetHwInstance(void) { return hw; }
struct terminal_driver Terminal;
uint8_t IMU_GetData(struct mpu6050_data_s *data) { (void)data; return 0; }
void IMU_GetDiag(int8_t *error, uint8_t *addr) { *error = 0; *addr = 0; }
void vTaskDelay(uint32_t delay) { fake_now += delay; }
void taskYIELD(void) {}
void xTaskCreateStatic(void(*task)(void*),const char *name,unsigned size,void *arg,unsigned priority,
                       StackType_t *storage,StaticTask_t *state)
{
    (void)task; (void)name; (void)size; (void)arg; (void)priority; (void)storage; (void)state;
}

int main(void)
{
    static const struct maxon_driver motor_io = {Set, Get, Get, Enable, Disable};
    static const struct bus_device_s devices[] = {{0,34},{0,33},{0,35},{0,17}};
    static const struct hw_instance_s instance = {&motor_io,0,0,devices};
    hw = &instance;
    config = OdomBaseline;
    DisableDrive();
    assert(enabled == 0);

    totals[0] = INT32_MAX;
    Step();
    assert(Flags() == (7 | BASELINED));
    totals[0] = INT32_MIN;
    Step();
    assert(Flags() == (7 | INTEGRATED));
    assert(pose.x < 0 && pose.x > -0.00001f);

    int32_t previous = reference[1];
    OdomPose before = pose;
    totals[1] += 700;
    bad_mask = 4;
    Step();
    assert(Flags() == 3);
    assert(reference[1] == previous && pose.x == before.x && stats.errors[2] == 1);
    bad_mask = 0;
    totals[1] += 700;
    Step();
    assert(Flags() == (7 | INTEGRATED));
    assert(reference[1] == previous + 1400 && pose.x > before.x);

    const uint8_t lease[] = {2, 0xe8, 0x03, 0, 0};
    assert(Drive(lease) == OK && enabled == 7);
    const int32_t commands[] = {200000,0,0};
    const float invalid[] = {NAN,0,0};
    assert(SetBody((const uint8_t *)invalid) == INVALID);
    assert(SetTargets(commands) == OK && written[0] == 200000);
    for (unsigned i = 0; i < 26; ++i) Step();
    assert(enabled == 0 && written[0] == 0 && stats.watchdogs == 1);
    assert(SetTargets(commands) == NOT_ARMED);

    totals[2] = 1000000;
    Step();
    assert(Flags() & DISCONTINUITY);
    assert(Drive(lease) == NO_SAMPLE);
    const OdomPose new_pose = {1.0f, -0.5f, 1.0f};
    assert(ResetPose((const uint8_t *)&new_pose) == OK);
    Step();
    assert(Flags() == (7 | BASELINED));
    Step();
    assert(Flags() == (7 | INTEGRATED));
    assert(pose.x == new_pose.x && pose.y == new_pose.y && pose.yaw == new_pose.yaw);
    return 0;
}
