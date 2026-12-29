#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define TIM1 (&timer)
#define TIM_BDTR_MOE 32768
#define CLEAR_BIT(a,b) ((a)&=~(b))
#define HAL_GPIO_ReadPin(a,b) brake
#define CONTROLLER_TEMPERATURE_THRESHOLD 70
#define _T 2028
struct {int BDTR;} timer;
struct {int i_q_setpoint,i_d_setpoint,int_Temperature,u_abs,u_q,Voltage;} MS;
int ui8_setup_cmd,ui8_KV_detect_flag,drive_fault,ui8_setup_state,ui8_overcurrent,brake,adcData[9],ui16_throttle_offset;
uint32_t now,kv_start,ui8_hall_edges,ui16_ticks_since_hall,ui8_setup_progress,uint32_SPEEDx100_cumulated;
int16_t ui32_KV;
uint32_t HAL_GetTick(void){return now;}
int saves;
void learn_save(void){assert(!timer.BDTR);saves++;ui8_setup_state=3;}
static void learn_fail(void) {
    CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
    ui8_setup_cmd=ui8_KV_detect_flag=0;
    ui8_setup_state=4;
    MS.i_q_setpoint=MS.i_d_setpoint=0;
    if(!drive_fault) drive_fault=4;
}
static int learn_abort(void) {
    return drive_fault || ui8_overcurrent || MS.int_Temperature>=CONTROLLER_TEMPERATURE_THRESHOLD || !HAL_GPIO_ReadPin(Brake_GPIO_Port, Brake_Pin)
        || adcData[1] > ui16_throttle_offset+20;
}
static void stop_learning(void) {
    if(ui8_setup_cmd || ui8_setup_state==1 || ui8_setup_state==2) {
        CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
        ui8_setup_cmd=0;
        ui8_setup_state=4;
        if(!drive_fault) drive_fault=4;
    }
}

void tick(void){ do {
// KV spin-up: no timeout can count as success. Keep PWM off during flash writes.
            if (ui8_KV_detect_flag) {
                uint32_t elapsed=HAL_GetTick()-kv_start;
                if (learn_abort() || elapsed>=11000 || (elapsed>1200 && (ui8_hall_edges<2 || ui16_ticks_since_hall>1000))) {
                    learn_fail();
                    continue;
                }
                ui8_KV_detect_flag=30+elapsed/50;
                ui8_setup_progress=75+elapsed/460;
                if (ui8_hall_edges>=2 && MS.Voltage && MS.u_q>0 && uint32_SPEEDx100_cumulated) {
                    uint32_t k=(uint32_SPEEDx100_cumulated*_T)/(MS.Voltage*MS.u_q);
                    if (k && k<2048) {
                        ui32_KV=(int16_t)(ui32_KV-(ui32_KV>>4)+(int32_t)k);
                        if (MS.u_abs>1900 && elapsed>1200 && ui32_KV>0) {
                            CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
                            MS.i_q_setpoint=0;
                            ui8_KV_detect_flag=0;
                            if (learn_abort()) learn_fail();
                            else learn_save();
                            continue;
                        }
                    }
                }
            }

}while(0);}
void start(void){
 now=0;drive_fault=ui8_overcurrent=0; ui8_setup_state=2; ui8_KV_detect_flag=30;
 timer.BDTR=32768;brake=1;MS.Voltage=1440; MS.u_q=510;MS.u_abs=510;
 ui8_hall_edges=3;uint32_SPEEDx100_cumulated=8000;
}
int main(){
for(int j=0;j<7;j++){
 start();
 if(j==0) ui8_overcurrent=1;
 if(j==1) brake=0;
 if(j==2) {ui8_hall_edges=0;now=1201;}
 if(j==3) now=11000;
 if(j==4) stop_learning();
 if(j==5) drive_fault=2;
 if(j==6) adcData[1]=100;
 tick();assert(!timer.BDTR && ui8_setup_state==4 && !saves);
}
adcData[1]=0;start();MS.u_q=0; tick();MS.u_q=510;
for(now=0;now<10999;now++){unsigned last=ui8_setup_progress;tick();assert(ui8_setup_progress>=last && ui8_setup_progress<100);}
MS.u_abs=1901;tick();assert(saves==1 && !timer.BDTR);
puts("PASS KV stall, stop, brake, throttle, overcurrent, ADC, timeout, monotonic ramp, success");
}
