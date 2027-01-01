from pathlib import Path
import subprocess as sp
s=Path('Src/ionrise_hall_main.inc').read_text('latin1')
src="""#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
struct {unsigned ISR,IFCR,CCR,CNDTR,CR2,CCER,BDTR;} regs;
#define DMA1 (&regs)
#define TIM1 DMA1
#define ADC1 DMA1
#define DMA1_Channel1 DMA1
#define DMA_ISR_TEIF1 8
#define DMA_ISR_TCIF1 2
#define DMA_IFCR_CGIF1 1
#define DMA_CCR_EN 1
#define ADC_CR2_SWSTART 1
#define TIM_CCER_CC1E 1
#define TIM_CCER_CC1NE 4
#define TIM_CCER_CC2E 16
#define TIM_CCER_CC2NE 64
#define TIM_CCER_CC3E 256
#define TIM_CCER_CC3NE 1024
#define CLEAR_BIT(a,b) ((a)&=~(b))
#define TIM_BDTR_MOE 32768
unsigned ui32_tim1_counter,adc_good,drive_fault,hadc1,ui8_adc_regular_flag;
uint16_t adc_frame[11],adcData[9];
#define CAL_V 25
struct {int32_t battery_voltage_max;} RS;
void HAL_ADC_ConvCpltCallback(unsigned *a){ui8_adc_regular_flag=1;}
void scope_trigger(int n){assert(n==253);}
""" +s[s.index('static int valid_frame'):s.index('void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)')]+"""
#define RS_FLAG(x) ext
void speed(unsigned ext, unsigned ui16_ticks_since_hall,unsigned expected){
 unsigned uint32_SPEEDx100_cumulated=50;
"""+next(l for l in s.splitlines() if 'ui16_ticks_since_hall > 1000) uint32_SPEEDx100' in l)+"""
 assert(uint32_SPEEDx100_cumulated==expected);
}
int main(){
 RS.battery_voltage_max=42000;
 uint16_t a[]={1452,725,1011,1041,1064,2048,3,1724,1495,725,1452};
 for(int j=0;j<11;j++){
 for(int i=0;i<11;i++)adc_frame[i]=a[(i+j)%11];
 assert(valid_frame(adc_frame)==(j==0));}
 uint16_t b[]={1712,1453,728,1011,1040,1064,2049,3,1495,728,1453};
 assert(!valid_frame(b));
 memcpy(adc_frame,a,sizeof a);
 adc_scan();assert(!adc_good && regs.CNDTR==11);
 regs.ISR=2;regs.CNDTR=0;adc_scan();assert(adc_good==1 && adcData[1]==725);
 regs.CNDTR=0;adc_scan();
 adc_frame[3]=1002;regs.CNDTR=0;adc_scan();assert(adcData[3]==1041);
 adc_frame[3]=1041;regs.CNDTR=0;adc_scan();assert(adcData[3]==1041);
 adc_frame[3]=1075;regs.CNDTR=0;adc_scan();assert(adcData[3]==1041);
 regs.CNDTR=0;adc_scan();assert(adcData[3]==1075);
 regs.BDTR=32768;regs.CCER=0x1555;
 regs.CNDTR=0;adc_frame[1]=1452;adc_scan();
 assert(drive_fault==2 && !regs.BDTR && regs.CCER==4096 && adcData[1]==725);
 drive_fault=0;regs.ISR=0;adc_scan();adc_scan();assert(!drive_fault);adc_scan();assert(drive_fault==2);
 drive_fault=0;regs.BDTR=32768;regs.CCER=0x1555;
 regs.ISR=2;regs.CNDTR=0;adc_frame[1]=725;adc_scan();assert(!drive_fault);
 regs.CNDTR=0;adc_scan();assert(drive_fault==2 && !regs.BDTR && regs.CCER==4096);
 speed(0,1000,50);speed(0,1001,0);speed(1,1001,50);
 puts("PASS ADC shifts, fault replay, DMA timeout, outputs, stopped speed");
 {
  uint16_t v[11];
  memcpy(v,a,sizeof a);
  RS.battery_voltage_max=54600;          // 13S 54.6 V
  v[0]=v[10]=2160; assert(valid_frame(v)); // 54.0 V
  v[0]=v[10]=2184; assert(valid_frame(v)); // 54.6 V
  v[0]=v[10]=0; assert(!valid_frame(v));
  v[0]=v[10]=4000; assert(!valid_frame(v));
  RS.battery_voltage_max=58800;          // 14S 58.8 V
  v[0]=v[10]=2352; assert(valid_frame(v));
  v[0]=v[10]=1804; assert(valid_frame(v)); // above the old 45 V ceiling
  RS.battery_voltage_max=42000;
  v[0]=v[10]=1452; assert(valid_frame(v));
  v[0]=v[10]=2001; assert(!valid_frame(v)); // just above 36 V full charge + 8 V
 }
 puts("PASS 13S/14S battery ADC window and broken-reading rejection");
}"""
Path("adtest.c").write_text(src)
sp.run(['zig','cc','-O1','-fsanitize=undefined','adtest.c','-o','adtest.exe'],check=True)
sp.run(['./adtest.exe'],check=True)
