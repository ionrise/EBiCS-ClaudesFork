import sys
from pathlib import Path
import subprocess as sp,struct,zlib
s=Path('Src/ionrise_hall_main.inc').read_text('latin1')
def cut(x,y):
 i=s.index(x);return s[i:s.index(y,i)]
assert 'i32_uq_coast' not in s and 'RS.fw_current_max=315;' in s
c=r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define HYBRID 1
#define TIM1 (&t)
#define TIM2 (&t)
#define TIM_SR_CC1IF 2
#define TIM_BDTR_MOE 32768
#define READ_BIT(r,b) ((r)&(b))
#define SET_BIT(r,b) ((r)|=(b))
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define __disable_irq() locked=1
#define __enable_irq() locked=0
#define __HAL_TIM_SET_COUNTER(a,b) ((void)0)
#define speed_PLL(a,b,c) ((void)0)
#define sign(x) ((x)>0?1:-1)
#define get_standstill_position() ((void)0)
typedef int32_t q31_t;
struct {int BDTR,SR,CCR1,CCR2,CCR3;} t;
struct {int IDR;} gpioa;
#define GPIOA (&gpioa)
struct {int i_q_setpoint,hall_angle_detect_flag,u_q,u_d;} MS;
struct {int integral_part,out;} PI_id,PI_iq;
struct {uint32_t fw_erpm;} RS;
int q31_i_q_fil,q31_i_d_fil,ui8_KV_detect_flag,ui8_hyb_mode,brake_flag,ui8_hall_edges; volatile uint16_t ui16_ticks_since_hall;
int i32_fw_id, q31_t_Battery_Current_accumulated, fresh=1,uint16_mapped_throttle,adcData[8],ui16_throttle_offset=735;
int drive_fault,ui8_overcurrent,ui8_setup_state,i32_iq_ramped16,uint16_half_rotation_counter,uint16_full_rotation_counter;
int locked,ui16_hyb_w,ui16_hyb_agree,i32_hyb_dth,hyb_rate,hyb_phase,q31_hyb_obs_old,q31_hyb_obs,i32_dtheta,ui16_moe_cycles;
int fw_ramp,i32_fw_id16,i32_u_demand16,ui8_oc_count,i8_recent_rotor_direction,i8_direction=1,i8_reverse_flag=1,ui16_timertics,ui8_hall_state=3;
uint32_t uint32_tics_filtered;
""".replace('u_q,u_d;', 'u_q,u_d,Battery_Current;')+cut('static uint8_t restart_blocked;', 'static int32_t i32_u_demand16')+"""
void tick(int target){
MS.i_q_setpoint=target;
do{
#ifndef SENSORLESS
"""+cut('// Stay in closed-loop','\n#ifdef SENSORLESS\n\t\t\t\tsensorless_reset();')+"""
}
}while(0);
assert(!locked);
}
int cap(int rate0){
int limit=789;
i32_dtheta=rate0*256;
"""+cut('// RPM limit / bench ceiling','\n\t\t\t}\n\t\t\tint32_t room')+"""
return limit;
}
int main(void){
MS.hall_angle_detect_flag=1;t.BDTR=32768;gpioa.IDR=3;
PI_iq.integral_part=1814*1024;ui8_hyb_mode=1;ui16_hyb_w=256;
for(int n=0;n<8000;n++){ui16_ticks_since_hall=n%6;tick(0);assert(t.BDTR);}
adcData[1]=773;uint16_mapped_throttle=4;tick(4);
assert(t.BDTR && ui8_hyb_mode==1 && ui16_hyb_w==256 && PI_iq.integral_part==1814*1024);
t.BDTR=0;i8_recent_rotor_direction=-1;ui8_hall_edges=3;tick(4);
assert(t.BDTR && !restart_blocked && i8_recent_rotor_direction==-1 && ui8_hall_edges==3);
ui16_ticks_since_hall=5000;tick(0);assert(!t.BDTR);
t.SR=2;ui16_ticks_since_hall=4;tick(4);assert(!t.BDTR && !restart_blocked);
t.SR=0;tick(4);assert(t.BDTR && !restart_blocked);
tick(0);ui16_ticks_since_hall=5000;tick(0);assert(!t.BDTR);
ui8_overcurrent=1;tick(4);assert(!t.BDTR);ui8_overcurrent=0;
drive_fault=1;tick(4);assert(!t.BDTR);drive_fault=0;
ui16_ticks_since_hall=5000;tick(4);assert(t.BDTR && !PI_iq.integral_part && !ui8_hyb_mode);
tick(0);ui16_ticks_since_hall=5000;tick(0);assert(!t.BDTR);
ui8_KV_detect_flag=30;ui16_ticks_since_hall=1;tick(30);assert(!t.BDTR && !restart_blocked);
ui16_ticks_since_hall=1001;tick(30);assert(t.BDTR);ui8_KV_detect_flag=0;
puts("PASS zero command, tiny reapply, backwards rolling start, pending IRQ, faults and KV start gate");
for(int k=0;k<4;k++){
 RS.fw_erpm=(uint32_t[]){0,9000,10800,60000}[k];
 int last=789;
 for(int n=0;n<600000;n++){
 int v=cap(n);assert(v<=last && v>=0 && cap(-n)==v);
 if(n>=512000)assert(!v);
 last=v;
 }}
ui16_hyb_w=256;hyb_rate=-512000*256;assert(!cap(0));
ui16_hyb_w=0;ui16_ticks_since_hall=2;ui8_hall_edges=2;uint32_tics_filtered=166*8;
assert(!cap(0));uint32_tics_filtered=180*8;assert(cap(0)>0 && cap(0)<789);
uint32_tics_filtered=8000;
for(int n=0;n<6;n++)hall_speed_guard(166);
assert(hall_overspeed && !cap(0));
for(int n=0;n<6;n++)hall_speed_guard(200);
assert(!hall_overspeed && cap(0)==789);
puts("PASS symmetric taper, Hall override, observer override, zero and excessive profile limits");
}
"""
Path('coasttest.c').write_text(c)
sp.run(['zig','cc','-fsanitize=undefined','-O1','coasttest.c','-o','coasttest.exe'],check=True)
sp.run(['./coasttest.exe'],check=True)
from pathlib import Path
import subprocess as sp
s=Path('Src/ionrise_hall_main.inc').read_text('latin1')
def cut(x,y):
 i=s.index(x);return s[i:s.index(y,i)]
assert s.rindex('FOC_calculation(')<s.index('dyn_adc_state();')<s.index('TIM1->CCR1 =  (uint16_t) switchtime')
assert 'TIM_CCMR2_OC4PE' in s
c="""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define TRIGGER_DEFAULT 2020
#define TIM_SR_CC1IF 2
#define ION_THREE_DUTY 1700
struct {int char_dyn_adc_state;} MS;
int adc_three, i16_ph1_current, i16_ph2_current;
struct timer{int CCR4,SR;} t;
#define TIM1 (&t)
#define TIM2 (&t)
uint16_t switchtime[3];
"""+cut('static void dyn_adc_state(void){','static void set_inj_channel(char state){')+"""
int check(int a,int b,int c){
 switchtime[0]=a;switchtime[1]=b;switchtime[2]=c;
 dyn_adc_state();
 int n=(MS.char_dyn_adc_state+1)%3;
 int h=switchtime[n];
 for(int i=0;i<3;i++)if(i!=n){
 assert(switchtime[i]<=h);
 if(t.CCR4!=2020)assert(t.CCR4-switchtime[i]>=350 && h-t.CCR4>=350);
 }
 return MS.char_dyn_adc_state;
}
int main(){
 assert(check(335,1235,1692)==1 && t.CCR4==2020);
 assert(check(1279,1667,360)==3 && t.CCR4==2020);
 for(int a=0;a<=2028;a+=13)for(int b=0;b<=2028;b+=13)for(int c=0;c<=2028;c+=13)check(a,b,c);
 for(int pending=0;pending<2;pending++)for(int i=0;i<=460;i++){
 t.SR=pending*2;
 uint16_t ui16_tim2_recent=i,ui16_timertics=460;
 """+cut('if ((TIM2->SR & TIM_SR_CC1IF)','if (MS.hall_angle_detect_flag)')+"""
 assert(ui16_tim2_recent==((pending && i<230)?460:i));
 }
 puts("PASS trip pairs, 157^3 vectors incl ties, trigger clearance when shifted, pending IRQ");
}
"""
Path('coastADC.c').write_text(c)
sp.run(['zig','cc','-O1','-fsanitize=undefined','coastADC.c','-o','coastADC.exe'],check=True)
sp.run(['./coastADC.exe'],check=True)
for p in ['railtest37.py','railmain.py','adtest37.py','ncunit37.py']:
 sp.run([sys.executable,p],check=True)
from pathlib import Path
import subprocess as sp
s=Path('Src/ionrise_hall_main.inc').read_text('latin1')
def cut(t,x,y):
 i=t.index(x);return t[i:t.index(y,i)]
g=Path('guardtest.c').read_text()
g=g.replace(cut(g,'// KV spin-up:', '}while(0);'),cut(s,'// KV spin-up:', '#endif')).replace('int ui8_setup_cmd','int ui8_hyb_mode; int ui8_setup_cmd')
gate=next(l for l in s.splitlines() if 'observer not ready / not running' in l)
c=g+"""
void test_observer(void){
int ui16_hyb_agree=0,ui16_hyb_bad=0,ui8_hyb_sw=0,ui16_hyb_invalid=0;
int i32_hyb_flux=2706,ui16_hyb_learned=34998,ui8_moe=1,ad=0,residual=0;
"""+cut(s,'#define HYB_HZ','#define HYB_DISAGREE')+"""
for(int k=0;k<11000;k++){
 int s=HYB_HZ(180);
 ui8_KV_detect_flag=k<10000?113:0;
"""+gate+"""
switch(ui8_hyb_mode){
"""+cut(s,'case 0:\n\t\tui16_hyb_agree','case 1:')+"""
}
assert(ui8_hyb_mode==(k>=10511));
}
puts("PASS KV remains on Hall and normal hybrid resumes after 512 agreeing ticks");}
"""
c=c.replace('int main(){','void test_observer(void); int main(){test_observer();ui8_hyb_mode=0;')
Path('coastKV.c').write_text(c)
sp.run(['zig','cc','-fsanitize=undefined','coastKV.c','-o','coastKV.exe'],check=True)
sp.run(['./coastKV.exe'],check=True)
