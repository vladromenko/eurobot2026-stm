#!/usr/bin/env python3
"""Run the real master, AX, Maxon and BMS code with simulated UART/RTOS, never hardware."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include "dynamixel_ax.h"
#include "maxon.h"
#include "bms_board.h"
#include MASTER_SOURCE

USART_TypeDef port3, port6, port4;
static USART_TypeDef* ports[] = {USART3, USART6, UART4};
static struct usartx_line_resources_s lines[3];
static struct tx_fifo_element_s tx_storage[3][9];
static struct rx_fifo_element_s rx_storage[3];
static unsigned pending[3], tx_count, reset_count, stop_rx_count;
static uint8_t reply_data[MAX_DATA_LENGTH], reply_error, drop_reply;
static int reply_length = -1;

/* FIFO is an in-memory queue; real packet construction and callbacks run unchanged.
   InitLine's STM32-only pointer arithmetic is bypassed on a 64-bit host. */
void FIFO_StructInit(struct fifo_s* f, void* p, uint32_t count, uint32_t size) {
    *f = (struct fifo_s){.fifo_bot_edge_ptr=p, .fifo_size=count, .fifo_element_size=size};
}
uint8_t FIFO_IsNotFull(struct fifo_s* f) { return f->elements_count < f->fifo_size; }
uint8_t FIFO_IsNotEmpty(struct fifo_s* f) { return f->elements_count != 0; }
uint8_t FIFO_Add(struct fifo_s* f, void* data) {
    assert(FIFO_IsNotFull(f));
    memcpy((uint8_t*)f->fifo_bot_edge_ptr + f->elements_count * f->fifo_element_size, data, f->fifo_element_size);
    f->elements_count++;
    return 0;
}
uint8_t FIFO_Remove(struct fifo_s* f, void* data) {
    assert(FIFO_IsNotEmpty(f));
    memcpy(data, f->fifo_bot_edge_ptr, f->fifo_element_size);
    f->elements_count--;
    memmove(f->fifo_bot_edge_ptr, (uint8_t*)f->fifo_bot_edge_ptr + f->fifo_element_size,
            f->elements_count * f->fifo_element_size);
    return 0;
}
static int line_index(struct usartx_line_resources_s* l) {
    for (int i=0; i<3; i++) if (l==&lines[i]) return i;
    assert(0); return -1;
}
static struct usartx_line_resources_s* resources(USART_TypeDef* u) {
    for (int i=0; i<3; i++) if (u==ports[i]) return &lines[i];
    assert(0); return NULL;
}
static void start_tx(struct usartx_line_resources_s* l, uint32_t length) {
    assert(length == tx_storage[line_index(l)][0].packet.length + 4U);
    tx_count++; pending[line_index(l)]=1;
}
static void noop(struct usartx_line_resources_s* l) { (void)l; }
static void stop_rx(struct usartx_line_resources_s* l) { (void)l; stop_rx_count++; }
static void set_timeout(struct usartx_line_resources_s* l, uint32_t us) { (void)l; assert(us==2000); }
static void reset_timeout(struct usartx_line_resources_s* l) { (void)l; reset_count++; }
static struct usartx_control_s control = {resources,start_tx,noop,noop,stop_rx,set_timeout,reset_timeout};

static void setup(void) {
    usartx_control=&control;
    memset(lines,0,sizeof(lines)); memset(tx_storage,0,sizeof(tx_storage));
    memset(rx_storage,0,sizeof(rx_storage)); memset(pending,0,sizeof(pending));
    memset(reply_data,0,sizeof(reply_data));
    reply_length=-1; reply_error=drop_reply=0; tx_count=reset_count=stop_rx_count=0;
    for (int i=0; i<3; i++) {
        lines[i].tx_buffer=(uint8_t*)tx_storage[i]; lines[i].rx_buffer=(uint8_t*)&rx_storage[i];
        lines[i].tx_buffer_size=sizeof(tx_storage[i]); lines[i].rx_buffer_size=sizeof(rx_storage[i]);
        FIFO_StructInit(&lines[i].tx_fifo,&tx_storage[i][1],8,sizeof(struct tx_fifo_element_s));
    }
}
static void tx_complete(int i) {
    assert(pending[i]); pending[i]=0; TxCompleteCallback(&lines[i]);
}
static void reply(int i, uint8_t id, uint8_t length, uint8_t error) {
    assert(length<=MAX_DATA_LENGTH);
    struct packet_s* p=&rx_storage[i].packet;
    memset(p,0,sizeof(*p));
    p->header1=p->header2=0xff; p->packet_id=id; p->length=length+2; p->instruction_error=error;
    memcpy(p->param_crc,reply_data,length); p->param_crc[length]=Calc_CRC(p);
    RxCompleteCallback(&lines[i],length+6U);
}
void test_yield(void) {
    for (int i=0; i<3; i++) {
        if (pending[i]) {
            struct tx_fifo_element_s* tx=&tx_storage[i][0];
            uint8_t replies=tx->responses_number;
            uint8_t id=tx->packet.packet_id;
            uint8_t length=reply_length>=0 ? reply_length :
                tx->packet.instruction_error==Read_CMD ? tx->packet.param_crc[1] : 0;
            tx_complete(i);
            if (replies) {
                if (drop_reply) RxTimeoutCallback(&lines[i]);
                else reply(i,id,length,reply_error);
            }
        }
    }
}
static void word16(uint16_t value) { memcpy(reply_data,&value,2); }
static void word32(int32_t value) { memcpy(reply_data,&value,4); }

static void test_packets(void) {
    setup();
    struct dynamixel_master_response_s first={0}, second={0};
    DynamixelMaster.Ping(USART3,8,&first);
    DynamixelMaster.Ping(USART3,13,&second);
    tx_complete(0);
    reply(0,13,0,0);
    assert(!first.is_data_ready && !second.is_data_ready && lines[0].is_line_busy);
    assert(tx_count==1 && reset_count==0 && stop_rx_count==0);
    RxCompleteCallback(&lines[0],262); /* Must not wrap to uint8_t length 6. */
    assert(!first.is_data_ready && reset_count==0);
    reply(0,8,0,0);
    assert(first.is_data_ready && !first.bus_error && !second.is_data_ready && tx_count==2);
    tx_complete(0); reply(0,13,0,0);
    assert(second.is_data_ready && !second.bus_error && !lines[0].is_line_busy);

    /* A reply on one UART cannot finish a request on another. */
    setup(); first=(struct dynamixel_master_response_s){0}; second=first;
    DynamixelMaster.Ping(USART3,8,&first); DynamixelMaster.Ping(USART6,0x21,&second);
    tx_complete(0); tx_complete(1); reply(0,0x21,0,0);
    assert(!first.is_data_ready && !second.is_data_ready);
    reply(1,0x21,0,0); assert(second.is_data_ready && !first.is_data_ready);
    reply(0,8,0,0); assert(first.is_data_ready);

    setup(); first=(struct dynamixel_master_response_s){0};
    DynamixelMaster.Ping(USART3,8,&first); tx_complete(0); reply(0,106,0,0);
    for (int i=0; i<3; i++) {
        RxTimeoutCallback(&lines[0]);
        if (pending[0]) tx_complete(0);
    }
    assert(first.is_data_ready && first.bus_error && tx_count==3 && !lines[0].is_line_busy);

    struct packet_s p={.header1=0xff,.header2=0xff,.packet_id=8,.length=2};
    p.param_crc[0]=Calc_CRC(&p);
    for (uint32_t n=0; n<6; n++) assert(VerifyPacket(&p,n));
    assert(!VerifyPacket(&p,6));
    assert(VerifyPacket(&p,7) && VerifyPacket(&p,262) && VerifyPacket(&p,UINT32_MAX));
    p.param_crc[0]^=1; assert(VerifyPacket(&p,6));
    p.header1=0; assert(VerifyPacket(&p,6)); p.header1=0xff;
    p.length=0; assert(VerifyPacket(&p,6)); p.length=1; assert(VerifyPacket(&p,6));
    p.length=MAX_DATA_LENGTH+3; assert(VerifyPacket(&p,sizeof(p)));
    p.length=255; assert(VerifyPacket(&p,259));
    p.length=MAX_DATA_LENGTH+2; p.param_crc[MAX_DATA_LENGTH]=Calc_CRC(&p);
    assert(!VerifyPacket(&p,MAX_DATA_LENGTH+6));

    setup(); first=(struct dynamixel_master_response_s){0};
    for (unsigned i=0; i<MAX_DATA_LENGTH; i++) reply_data[i]=i;
    DynamixelMaster.Read(USART3,8,36,MAX_DATA_LENGTH,&first); test_yield();
    assert(first.is_data_ready && !first.bus_error && first.data_length==MAX_DATA_LENGTH);
    assert(!memcmp(first.data,reply_data,MAX_DATA_LENGTH));
    puts("PASS: wrong ID and UART isolation, FIFO progression, timeout/retries, checksum and bounded full-width DMA length");
}

static void test_ax(void) {
    setup();
    const uint8_t ids[]={8,13,106};
    for (unsigned i=0; i<sizeof(ids); i++) {
        assert(!Dynamixel_AX.Ping(USART3,ids[i]));
        uint16_t angle=999; int16_t load=999;
        word16(512); assert(!Dynamixel_AX.GetAngle(USART3,ids[i],&angle) && angle==150);
        word16(1023); assert(!Dynamixel_AX.GetAngle(USART3,ids[i],&angle) && angle==300);
        word16(25); assert(!Dynamixel_AX.GetPresentLoad(USART3,ids[i],&load) && load==25);
        word16(1049); assert(!Dynamixel_AX.GetPresentLoad(USART3,ids[i],&load) && load==-25);
    }
    const struct { uint8_t drop, error; int length; uint16_t position, load; } failures[]={
        {1,0,-1,100,100}, {0,OVERHEATING_ERROR,-1,100,100},
        {0,0,0,100,100}, {0,0,1,100,100}, {0,0,3,100,100},
        {0,0,-1,1024,2048}, {0,0,-1,65535,65535}
    };
    for (unsigned i=0; i<sizeof(failures)/sizeof(failures[0]); i++) {
        uint16_t angle=123; int16_t load=-123;
        drop_reply=failures[i].drop; reply_error=failures[i].error; reply_length=failures[i].length;
        word16(failures[i].position);
        assert(Dynamixel_AX.GetAngle(USART3,8,&angle) && angle==123);
        word16(failures[i].load);
        assert(Dynamixel_AX.GetPresentLoad(USART3,8,&load) && load==-123);
    }
    drop_reply=0; reply_error=0;
    reply_length=1; assert(Dynamixel_AX.Ping(USART3,8));
    reply_length=-1; reply_error=OVERLOAD_ERROR; assert(Dynamixel_AX.Ping(USART3,8));
    reply_error=0; drop_reply=1; assert(Dynamixel_AX.Ping(USART3,8));
    puts("PASS: actual AX ID 8/13/106 angle/load decoding; no output mutation on timeout, device error, short/long reply or invalid raw value");
}

static void test_maxon_errors(void) {
    setup();
    const struct { uint8_t drop, error; int length; } failures[]={
        {1,0,-1}, {0,OVERLOAD_ERROR,-1}, {0,RANGE_ERROR,-1},
        {0,0,0}, {0,0,1}, {0,0,3}, {0,0,9}
    };
    for (unsigned i=0; i<sizeof(failures)/sizeof(failures[0]); i++) {
        int32_t speed=123, ticks=456; uint32_t low=100, high=200;
        drop_reply=failures[i].drop; reply_error=failures[i].error; reply_length=failures[i].length;
        assert(Maxon.Get_TPM(USART6,0x21,&speed) && speed==123);
        assert(Maxon.GetTotalTicks(USART6,0x21,&ticks) && ticks==456);
        assert(Maxon.GetRange_TPM(USART6,0x21,&low,&high) && low==100 && high==200);
    }
    drop_reply=0; reply_error=0; reply_length=8;
    int32_t speed=123; uint32_t low=100, high=200;
    assert(Maxon.Get_TPM(USART6,0x22,&speed) && speed==123);
    reply_length=4;
    assert(Maxon.GetRange_TPM(USART6,0x22,&low,&high) && low==100 && high==200);
    reply_length=1; assert(Maxon.Ping(USART6,0x23));
    reply_length=-1; reply_error=OVERLOAD_ERROR; assert(Maxon.Ping(USART6,0x23));
    reply_error=0; drop_reply=1; assert(Maxon.Ping(USART6,0x23));
    puts("PASS: Maxon rejects timeout/device error and short/long replies without publishing bogus speed, encoder or range");
}

static void test_other_clients(void) {
    setup();
    const uint8_t ids[]={0x22,0x21,0x23};
    for (unsigned i=0; i<sizeof(ids); i++) {
        assert(!Maxon.Ping(USART6,ids[i]));
        int32_t value=0; word32(-12345);
        assert(!Maxon.Get_TPM(USART6,ids[i],&value) && value==-12345);
        word32(987654); assert(!Maxon.GetTotalTicks(USART6,ids[i],&value) && value==987654);
        uint32_t bottom=100,top=200000,low=0,high=0;
        memcpy(reply_data,&bottom,4); memcpy(reply_data+4,&top,4);
        assert(!Maxon.GetRange_TPM(USART6,ids[i],&low,&high) && low==bottom && high==top);
        Maxon.Set_TPM(USART6,ids[i],1000); test_yield();
        Maxon.Enable(USART6,ids[i]); test_yield();
        Maxon.Disable(USART6,ids[i]); test_yield();
        assert(!lines[1].is_line_busy);
    }
    assert(!BMS.Ping(UART4,0x11));
    uint16_t value=0; word16(14800);
    assert(!BMS.GetBatteryVoltage(UART4,0x11,&value) && value==14800);
    word16(1234); assert(!BMS.GetBatteryCurrent(UART4,0x11,&value) && value==1234);
    uint8_t byte=0; reply_data[0]=75;
    assert(!BMS.GetBattery_SOC(UART4,0x11,&byte) && byte==75);
    reply_data[0]=4; assert(!BMS.GetBatteryCellsNumber(UART4,0x11,&byte) && byte==4);
    uint16_t cells[]={3700,3701,3702,3703}, actual[4]={0};
    memcpy(reply_data,cells,8);
    assert(!BMS.GetBatteryCellsVoltage(UART4,0x11,actual) && !memcmp(cells,actual,8));
    struct bms_battery_state_s battery={0};
    word32(12000); memcpy(reply_data+4,cells,8);
    value=14806; memcpy(reply_data+12,&value,2); value=810; memcpy(reply_data+14,&value,2);
    reply_data[16]=75; reply_data[17]=4;
    assert(!BMS.GetBatteryState(UART4,0x11,&battery));
    assert(battery.power_consumption_mw==12000 && battery.batt_voltage_mv==14806);
    assert(battery.batt_current_ma==810 && battery.batt_soc==75 && battery.cells_number==4);
    assert(!memcmp(cells,battery.cells_voltage_mv,8));
    assert(!BMS.SetCalibrationValue(UART4,0x11,BMS_CALIBRATION_BATT_VOLTAGE,1234));
    uint8_t sync_ids[]={0x22,0x21,0x23}, data[12]={0};
    DynamixelMaster.SyncWrite(USART6,sync_ids,3,MAXON_TPM,data,4,NULL);
    test_yield(); assert(!lines[1].is_line_busy);
    puts("PASS: real Maxon PING/4/8-byte READ/unicast WRITE and BMS PING/1/2/8/18-byte READ/calibration WRITE; broadcast SyncWrite unchanged");
}
int main(void) { test_packets(); test_ax(); test_maxon_errors(); test_other_clients(); }
'''

with tempfile.TemporaryDirectory(prefix='eurobot-dynamixel-') as tmp:
    folder = Path(tmp)
    (folder / 'std_def.h').write_text('#include <stdint.h>\n#include <stddef.h>\n#include <string.h>\n')
    (folder / 'stm32f4xx_ll_usart.h').write_text('''#pragma once
typedef struct { int unused; } USART_TypeDef;
extern USART_TypeDef port3, port6, port4;
#define USART3 (&port3)
#define USART6 (&port6)
#define UART4 (&port4)
''')
    (folder / 'task.h').write_text('''#pragma once
void test_yield(void);
#define taskYIELD() test_yield()
#define vTaskSuspendAll() ((void)0)
#define xTaskResumeAll() ((void)0)
''')
    for name in ('FreeRTOS.h', 'timers.h', 'queue.h', 'semphr.h', 'event_groups.h',
                 'stm32f4xx_ll_gpio.h', 'stm32f4xx_ll_dma.h', 'board_gpio_defines.h', 'usartx_timeout.h'):
        (folder / name).write_text('')
    (folder / 'test.c').write_text(HARNESS)
    binary = folder / 'test'
    # Existing unimplemented command stubs and STM32 pointer casts are compiled but
    # not exercised. Sanitizers cover the packet receiver and all real client calls.
    subprocess.run([*shlex.split(os.environ.get('CC', 'cc')), '-std=gnu99', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-parameter', '-Wno-pointer-to-int-cast', '-Wno-int-to-pointer-cast',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    '-I', str(folder), '-I', str(ROOT / 'Core/Lib/Include'), '-I', str(ROOT / 'Core/BSP/Include'),
                    f'-DMASTER_SOURCE="{ROOT / "Core/Lib/dynamixel_master.c"}"', str(folder / 'test.c'),
                    *[str(ROOT / 'Core/Lib' / name) for name in ('dynamixel_ax.c', 'maxon.c', 'bms_board.c')],
                    '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=10)
