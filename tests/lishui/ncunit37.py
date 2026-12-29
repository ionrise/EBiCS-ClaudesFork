from pathlib import Path
import subprocess as sp
s=Path("Src/ionrise_hall_main.inc").read_text("latin1")
d=Path("Src/ionrise_hall_display_ionrise.inc").read_text("latin1")
def extract(s,a,b):
 i=s.index(a);return s[i:s.index(b,i)]
src="""#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define TIM1 (&timer)
#define TIM_BDTR_MOE 32768
#define READ_BIT(r,b) ((r)&(b))
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define SPEEDFILTER 0
struct {int BDTR;} timer;
struct {int hall_angle_detect_flag,i_q_setpoint;} MS;
struct {int setpoint;} PI_iq;
uint32_t ui32_throttle_cumulated,uint32_SPEEDx100_cumulated;
uint16_t drive_trace[6],ui16_throttle_offset=726,ui16_throttle,ui16_moe_cycles,uint16_mapped_throttle;
uint8_t ui8_tone_on,ui8_KV_detect_flag,drive_age_max,drive_age,drive_fault,cause;
volatile uint16_t adcData[9];
void scope_trigger(int arg){cause=arg;}
void tick(void){
"""+extract(s,"// Kill stale drive","// Keep both physical")+"""
}
void sample_thr(void){
"""+extract(s,"uint16_t sample = adcData[1];","ui32_torque_cumulated_raw -=")+"""
ui16_throttle=ui32_throttle_cumulated>>4;
}
"""+extract(d,"uint8_t ionc_port_motor_stopped(void)","void ionc_port_control")+"""
struct {int IDR;} port;
#define GPIOA (&port)
int Hall_32=2,Hall_26=6,Hall_64=4,Hall_45=5,Hall_51=1,Hall_13=3;
int ui8_hall_state,ui8_hall_state_old,ui8_hall_edges,ui8_overflow_flag;
int q31_rotorposition_hall,q31_rotorposition_absolute;
"""+extract(s,"void get_standstill_position(){","q31_rotorposition_absolute = q31_rotorposition_hall;")+"""
q31_rotorposition_absolute = q31_rotorposition_hall; }
#define SET_BIT(r,b) ((r)|=(b))
#define __HAL_TIM_SET_COUNTER(a,b) ((void)0)
#define __enable_irq() ((void)0)
#define HYBRID
#define Stop 0
#define sign(q) 1
int i8_recent_rotor_direction,i8_direction=1,i8_reverse_flag=1,SystemState=0,ui16_timertics,ui8_overcurrent,ui8_hyb_mode;
int start(void){
 timer.BDTR=0;
 for(int k=0;k<1;k++){
"""+extract(s,"// Before releasing MOE","\n#ifdef SENSORLESS\n				sensorless_reset();")+"""
 }
 return timer.BDTR!=0;
}
int main(void){
 for(int j=0;j<=7;j++){
  port.IDR=j;ui8_hall_edges=12;
  assert(start()==(j>0 && j<7));
  if(j>0 && j<7) assert(q31_rotorposition_absolute==j);
  assert(!ui8_hall_edges && ui8_overflow_flag && ui8_hall_state_old==j);
 }
 port.IDR=3;drive_fault=1;assert(!start());drive_fault=0;
 ui8_overcurrent=1;assert(!start());ui8_overcurrent=0;
 puts("PASS all 8 Hall states and fault interlocks");
 MS.hall_angle_detect_flag=1;timer.BDTR=32768;
 adcData[1]=3023; MS.i_q_setpoint=1053;
 for(int k=0;k<2000;k++){if(k%15==0)drive_age=0;tick();sample_thr();assert(!drive_fault);}
 assert(ui16_throttle==3023);
 assert(!ionc_port_motor_stopped());
 drive_age=0;
 for(int k=1;k<=157;k++){tick();assert(!drive_fault && timer.BDTR);}
 tick();assert(drive_fault && !timer.BDTR && cause==254 && drive_trace[0]==158);
 MS.i_q_setpoint=0;assert(!ionc_port_motor_stopped());
 for(int k=0;k<=746;k++){
  adcData[1]=k;ui32_throttle_cumulated=3023*16;
  sample_thr(); assert(ui16_throttle==k && ionc_port_motor_stopped());
 }
 adcData[1]=747;assert(!ionc_port_motor_stopped());
 adcData[1]=720;uint16_mapped_throttle=15;assert(!ionc_port_motor_stopped());
 uint16_mapped_throttle=0;uint32_SPEEDx100_cumulated=120;assert(!ionc_port_motor_stopped());
 puts("PASS release filter, command age, reset gates");
}"""
Path("comm_unit.c").write_text(src)
sp.run(['zig','cc','-O1','-fsanitize=undefined','comm_unit.c','-o','comm_unit.exe'],check=True)
sp.run(['./comm_unit.exe'],check=True)
