#!/usr/bin/env python3
"""Compile actual kinematics with a host matrix backend; no board/motor IO."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STUB = r'''
#ifndef TEST_KINEMATICS
#define TEST_KINEMATICS
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define PI 3.14159265358979323846f
struct speed_s {float dx,dy,dphi;};
struct coord_s {float x,y,phi;};
struct kinematics_s {void(*MatrixInit)(void);void(*SpeedTo_TPM)(struct speed_s*,int32_t*);void(*TPM_ToSpeed)(int32_t*,struct speed_s*);void(*UpdatePath)(int32_t*,struct coord_s*);};
typedef struct {uint16_t numRows,numCols;float* pData;} arm_matrix_instance_f32;
static void arm_mat_init_f32(arm_matrix_instance_f32* m,uint16_t r,uint16_t c,float* p){m->numRows=r;m->numCols=c;m->pData=p;}
static void arm_mat_mult_f32(const arm_matrix_instance_f32* a,const arm_matrix_instance_f32* b,arm_matrix_instance_f32* out){
 assert(a->numCols==b->numRows && out->pData!=a->pData && out->pData!=b->pData);
 for(int i=0;i<a->numRows;i++)for(int j=0;j<b->numCols;j++){
  float sum=0;for(int k=0;k<a->numCols;k++)sum+=a->pData[i*a->numCols+k]*b->pData[k*b->numCols+j];
  out->pData[i*out->numCols+j]=sum;
 }
}
#define arm_cos_f32 cosf
#define arm_sin_f32 sinf
#define GPIOA 1
#define PWM7_PA2 4
static void LL_GPIO_SetOutputPin(int port,int pin){(void)port;(void)pin;assert(0);}
#endif
'''
HARNESS = r'''
#include KINEMATICS_SOURCE
int main(void){
 const struct speed_s cases[]={{.05f,0,0},{0,-.05f,0},{0,0,.2f},{-.2f,.2f,-.5f},{0,0,0}};
 for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++){
  struct speed_s input=cases[i],output;
  int32_t first[3],second[3];
  Kinematics.MatrixInit();Kinematics.SpeedTo_TPM(&input,first);
  Kinematics.MatrixInit();Kinematics.SpeedTo_TPM(&input,second);
  for(int j=0;j<3;j++)assert(first[j]==second[j]);
  Kinematics.TPM_ToSpeed(second,&output);
  assert(fabsf(output.dx-input.dx)<.00001f && fabsf(output.dy-input.dy)<.00001f && fabsf(output.dphi-input.dphi)<.00001f);
 }
 /* Frame turned by 180 deg: forward and left drive the wheels opposite to the original geometry */
 struct speed_s forward={.05f,0,0},left={0,.05f,0};int32_t wheels[3];
 Kinematics.SpeedTo_TPM(&forward,wheels);assert(wheels[0]<0 && wheels[1]>0 && wheels[2]==0);
 Kinematics.SpeedTo_TPM(&left,wheels);assert(wheels[0]<0 && wheels[1]<0 && wheels[2]>0);
 struct speed_s spin={0,0,.2f};int32_t tpm[3];Kinematics.SpeedTo_TPM(&spin,tpm);
 const float expected=.2f*.1075f*(30.f*21.f)/(PI*.03f)*4096.f;
 for(int i=0;i<3;i++)assert(fabsf(tpm[i]-expected)<2.f);
 puts("PASS: repeated initialization preserves translation/rotation, forward/inverse conversion and expected Maxon TPM");
}
'''
with tempfile.TemporaryDirectory(prefix='eurobot-kinematics-') as tmp:
    folder = Path(tmp)
    (folder / 'stub.h').write_text(STUB)
    for name in ('kinematics.h','arm_math.h','robot_behavior_routine.h','stm32f4xx_ll_tim.h','board_gpio_defines.h'):
        (folder / name).write_text('#include "stub.h"\n')
    (folder / 'test.c').write_text(HARNESS)
    subprocess.run([*shlex.split(os.environ.get('CC','cc')), '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(folder), f'-DKINEMATICS_SOURCE="{ROOT / "Core/App/kinematics.c"}"',
                    str(folder / 'test.c'), '-lm', '-o', str(folder / 'test')], check=True)
    subprocess.run([str(folder / 'test')], check=True)
