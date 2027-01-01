"""Compile the controller's actual handover, PI, link and STOP code with mocked peripherals."""
from pathlib import Path
import subprocess as sp

s = Path("Src/ionrise_hall_main.inc").read_text("latin1")
display = Path("Src/ionrise_hall_display_ionrise.inc").read_text("latin1")

def cut(a, b, text=s):
    i = text.index(a)
    return text[i:text.index(b, i)]

code = """
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#include "ionproto.h"
#define TIM1 (&timer)
#define TIM_BDTR_MOE 32768
#define CLEAR_BIT(reg,mask) ((reg)&=~(mask))
#define HAL_GPIO_WritePin(...) ((void)0)
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define scope_trigger(x) ((void)0)
#define CAL_I (38LL<<8)
#define _T 2028
#define P_FACTOR_I_Q 500
#define I_FACTOR_I_Q 20
#define EEPROM_CUR_KP 0
#define EEPROM_CUR_KI 1
int store[2];
#define EE_WriteVariable(k,v) (store[k]=(v))
struct {int BDTR;} timer;
struct {int stop,walk,walk_x10,power_pct;} ION;
struct {int assist_level,i_q_setpoint;} MS;
struct {int cur_gain_p,cur_gain_i,speed_limit,battery_voltage_max;} RS;
struct {int speedLimit;} MP;
struct {int gain_p,gain_i;} PI_id,PI_iq;
volatile uint16_t adcData[9];
uint16_t ui16_throttle_offset=735,uint16_mapped_throttle;
int ui8_Push_Assist_flag,ui8_setup_cmd,ui8_setup_state,drive_fault;
int ui8_gains_tuned,i16_learned_gain_p,i16_learned_gain_i;
""" + cut("void ionc_port_control(", "// the TELEMETRY", display) + """
int demand(int int32_temp_current_target){
""" + cut("if (ION.stop && int32_temp_current_target", "#endif") + """
return int32_temp_current_target;
}
""" + cut("void current_gains_apply(void) {","// steps 1 and 2") + """
void learn(int i32_pid_r_mohm,int i32_pid_l_uh) {
#define CAL_V 25
""" + cut("if (!RS.cur_gain_p && !RS.cur_gain_i)", "if (i8_direction_fwd == 1)") + """
}
""" + cut("#define HYB_HZ", "volatile uint8_t ui8_hyb_mode") + """
int ui8_hyb_mode,ui16_hyb_invalid,ui16_hyb_w,ui8_hyb_edges,ui8_hyb_losses;
int ui16_hyb_agree,ui16_hyb_bad,ui8_hyb_sw,ui8_hyb_disagree,ui32_hyb_since_edge;
uint8_t ui8_hyb_dbg[16],ui8_hyb_slot,ui8_hyb_st;
void step(int s,int ad) {
 int residual=0,ui8_moe=1;
""" + cut("if (ui8_hyb_mode < 2 && (ui16_hyb_invalid", "if (!ui8_moe) {") + """
}
int main(void){
 uint8_t in[ION_TQ_LEN]={0};
 in[ION_TQ_POWER_PCT]=100;
 adcData[1]=773;
 ionc_port_link_lost();ionc_port_control(in);
 assert(ION.stop && !demand(789) && demand(-2)==-2);
 adcData[1]=735;in[ION_TQ_FLAGS]=ION_CF_WALK;ionc_port_control(in);
 assert(!ION.stop && ION.walk);
 in[ION_TQ_FLAGS]=0;in[ION_TQ_ASSIST]=20;ionc_port_control(in);assert(MS.assist_level==20);
 in[ION_TQ_ASSIST]=0;ionc_port_control(in);assert(!ION.stop && demand(4)==4);
 for(int n=1;n<=2;n++){
  drive_fault=0;ui8_setup_state=n;timer.BDTR=32768;ionc_port_link_lost();
  assert(!timer.BDTR && ui8_setup_state==4 && drive_fault==4);
 }
 for(int n=0;n<3;n++){
    drive_fault=0;ui8_setup_state=n;ui8_setup_cmd=!n;timer.BDTR=32768;
    int ui8_overcurrent=0,action=ION_ACT_MOTOR_STOP;
    int stop_result;
""" + cut("if(action==ION_ACT_MOTOR_STOP)", "if(ui8_setup_state==1 || ui8_setup_state==2 || ui8_overcurrent)", display).replace("return ION_OK;", "stop_result=ION_OK;") + """
    assert(stop_result==0 && !timer.BDTR && ui8_setup_state==4 && drive_fault==5 && ION.stop);
 }
 puts("PASS manual STOP separate from link loss, output remains disabled");
 puts("PASS link loss, throttle, assist, walk and learning abort");
 RS.battery_voltage_max=42000;adcData[0]=1435;learn(52,77);
 printf("R52 L77 42V PI %d/%d\\n",PI_iq.gain_p,PI_iq.gain_i);
 assert(PI_iq.gain_p==116 && PI_id.gain_i==4 && store[0]==116 && store[1]==4);
 RS.cur_gain_p=107;RS.cur_gain_i=6;current_gains_apply();learn(52,78);
 assert(PI_iq.gain_p==107 && PI_id.gain_i==6 && store[0]==116);
 puts("PASS manual PI priority and learned PI persistence");
 timer.BDTR=32768;
 for(int k=0;k<767;k++)step(HYB_HZ(100),0);
 assert(ui8_hyb_mode==1 && ui16_hyb_w==256);
 ui16_hyb_invalid=33;step(HYB_HZ(100),0);assert(ui8_hyb_mode==2);
 ui8_hyb_edges=12;ui16_hyb_invalid=0;step(HYB_HZ(100),HYB_DISAGREE);assert(ui8_hyb_mode==2);
 step(HYB_HZ(100),0);assert(ui8_hyb_mode==1);
 ui16_hyb_invalid=33;step(HYB_HZ(100),0);step(HYB_HZ(20),0);
 assert(ui8_hyb_mode==3 && !timer.BDTR);
 ui8_hyb_mode=1;ui16_hyb_w=255;timer.BDTR=32768;step(HYB_HZ(100),0);
 assert(ui8_hyb_mode==3 && !timer.BDTR);
 puts("PASS observer handover, loss, angle disagreement, recovery and low-speed shutdown");
}
"""
Path("guards.c").write_text(code)
sp.run(["zig","cc","-O1","-fsanitize=undefined","guards.c","-o","guards.exe"],check=True)
sp.run(["./guards.exe"],check=True)
