#ifndef BENCH_STUBS_H
#define BENCH_STUBS_H
#include <stddef.h>
#include <stdint.h>

#define USART6 NULL
#define MAXON_TPM 0x10
#define BOARD_PING 0x00
#define BOARD_SET_SPEED 0x04
#define BOARD_GET_SPEED 0x05
#define BOARD_SET_COORD 0x06
#define BOARD_GET_COORD 0x07
#define BOARD_GET_BATTERY_STATE 0x08
#define BOARD_GET_IMU 0x18

enum { MAXON_MOTOR_1, MAXON_MOTOR_2, MAXON_MOTOR_3, BMS_BOARD };
struct bus_device_s { void *usart; uint8_t id; };
struct maxon_driver {
    void (*Set_TPM)(void*,uint8_t,int32_t);
    uint8_t (*GetTotalTicks)(void*,uint8_t,int32_t*);
    uint8_t (*Get_TPM)(void*,uint8_t,int32_t*);
    void (*Enable)(void*,uint8_t);
    void (*Disable)(void*,uint8_t);
};
struct dynamixel_master_response_s { uint8_t is_data_ready,bus_error,device_error,data_length,data[32]; };
struct dynamixel_driver {
    void (*Read)(void*,uint8_t,uint8_t,uint8_t,struct dynamixel_master_response_s*);
    void (*SyncWrite)(void*,uint8_t*,uint8_t,uint8_t,uint8_t*,uint8_t,void*);
};
struct bms_battery_state_s { uint8_t raw[18]; };
struct bms_driver { uint8_t (*GetBatteryState)(void*,uint8_t,struct bms_battery_state_s*); };
struct hw_instance_s {
    const struct maxon_driver *maxon;
    const struct dynamixel_driver *dynamixel_master;
    const struct bms_driver *bms;
    const struct bus_device_s *bus_devices;
};
const struct hw_instance_s *GetHwInstance(void);
struct terminal_request_s { uint8_t cmd,data_length,data[32]; };
struct terminal_response_s { uint8_t cmd,data_length,data[32]; };
struct terminal_driver {
    void (*SendResponse)(struct terminal_response_s*);
    uint8_t (*GetRequest)(struct terminal_request_s*);
};
extern struct terminal_driver Terminal;
struct mpu6050_data_s { float ax,ay,az,gx,gy,gz,temp_c; };
uint8_t IMU_GetData(struct mpu6050_data_s*);
void IMU_GetDiag(int8_t*,uint8_t*);
struct regs { uint32_t CYCCNT,CTRL,DEMCR; };
extern struct regs dummy_dwt,dummy_debug;
extern uint32_t SystemCoreClock;
#define DWT (&dummy_dwt)
#define CoreDebug (&dummy_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
typedef unsigned StaticTask_t;
typedef unsigned StackType_t;
uint32_t xTaskGetTickCount(void);
void vTaskDelay(uint32_t);
void taskYIELD(void);
void xTaskCreateStatic(void(*)(void*),const char*,unsigned,void*,unsigned,StackType_t*,StaticTask_t*);
#endif
