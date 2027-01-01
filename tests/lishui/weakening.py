from pathlib import Path
import subprocess as sp
r=Path.cwd()
s=(r/'Src/ionrise_hall_main.inc').read_text('latin1')
def cut(x,y):
 a=s.index(x);return s[a:s.index(y,a)]
c='''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#define CAL_I (38LL<<8)
#define HYBRID 1
#define _U_MAX 1928
struct {int i_d_setpoint,hall_angle_detect_flag,u_d,u_q,i_d;} MS;
struct {int fw_current_max,ph_current_max,regen_current_max,fw_erpm,fw_battery_current_max,fw_ramp_ms,fw_voltage_pct;} RS;
struct {int battery_current_max;} MP;
int fw_ramp,i32_fw_id,i32_u_demand16,ui8_KV_detect_flag,ui8_pid_state,brake_flag,hall_overspeed,q31_t_Battery_Current_accumulated,ui8_hall_edges,ui16_ticks_since_hall,ui8_BC_limit_flag;
'''+cut('static inline int fw_bus_ma','void hall_scale_voltage')+'''
int limit(int i32_iq_setpoint,int i32_uq_abs){
'''+cut('int fw=fw_control','// Reserve the larger')+'''
return i32_iq_setpoint;
}
int main(void){
RS.fw_current_max=315; RS.ph_current_max=973; MP.battery_current_max=18000;
MS.hall_angle_detect_flag=1;ui8_hall_edges=3;MS.u_q=1830;i32_u_demand16=1830*16;
for(int n=0;n<10000;n++){
 int q=limit(789,1830);
 assert(q>=0 && q*1830*266<=10000*16384);
 assert(-i32_fw_id==(n<8000?(n+1)*315/8000:315));
}
assert(!limit(0,1830) && i32_fw_id==-315);
for(int uq=21;uq<=2000;uq+=13)for(int ud=0;ud<=2000;ud+=19){
 MS.u_q=uq;MS.u_d=-ud;MS.i_d=-315;int q=limit(789,21);
 assert(q>=0 && (q==0 || ((long long)uq*q+ud*315)*266<=10000*16384));
 assert(limit(-789,21)==-q);
}
MS.u_d=0;MS.u_q=1800;
ui8_KV_detect_flag=1;limit(200,1800);assert(!i32_fw_id && !fw_ramp);
ui8_KV_detect_flag=0;ui8_pid_state=1;assert(!fw_control(20));
ui8_pid_state=0;hall_overspeed=1;assert(!fw_control(20)&&!fw_ramp);
hall_overspeed=0;fw_ramp=315*8000;i32_u_demand16=1600*16;
for(int i=0;i<8000;i++)assert(limit(0,1800)==0);
assert(!i32_fw_id && !fw_ramp);
assert(limit(789,1800)==(18000*16384)/(266*1800));
RS.fw_battery_current_max=4500;RS.fw_current_max=157;RS.fw_ramp_ms=1000;RS.fw_voltage_pct=85;
i32_u_demand16=1750*16;
for(int n=0;n<16000;n++){
 int q=limit(789,1800);
 assert(q>=0 && q*1800*266<=4500*16384 && -i32_fw_id==(n+1)*157/16000);
}
RS.fw_current_max=0;assert(limit(789,1800)==(18000*16384)/(266*1800) && !i32_fw_id);
RS.fw_current_max=157;fw_ramp=50*16000;MS.u_q=1830;
for(int n=0;n<2000;n++)assert(limit(0,1830)==0 && i32_fw_id==-50);
puts("PASS no additional weakening during high-voltage zero torque coast");
puts("PASS 12A Id, 10A bus model, 18A normal, learn, overspeed, coast");
}
'''
(r/'fwtest.c').write_text(c)
sp.run(['zig','cc','-fsanitize=undefined','-O1','fwtest.c','-o','fwtest.exe'],cwd=r,check=True)
sp.run([str((r/'fwtest.exe').resolve())],cwd=r,check=True)
