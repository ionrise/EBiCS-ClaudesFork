from pathlib import Path
import subprocess as sp
s=Path("Src/ionrise_hall_main.inc").read_text('latin1')
p=s[s.index('// Keep both physical'):s.index("CLEAR_BIT(TIM1->BDTR",s.index('// Keep both physical'))]
src="""#include <stdint.h>
#include <stdio.h>
#include <assert.h>
struct {uint32_t JDR1,JOFR1;} A,B;
struct {int char_dyn_adc_state;} MS;
#define ADC1 (&A)
#define ADC2 (&B)
#define READ_BIT(a,b) 1
int16_t i16_ph1_current,i16_ph2_current,i16_oc_limit=989;
uint8_t ui8_oc_count;
int tick(int a,int b){
 A.JDR1=(uint16_t)a;B.JDR1=(uint16_t)b;
"""+p+"""return 1;}}else ui8_oc_count=0;}return 0;}
int main(void){
for(int j=1;j<=3;j++){
 MS.char_dyn_adc_state=j; A.JOFR1=j==2?1062:1012; B.JOFR1=j==3?1062:1039;
 for(int k=0;k<4096;k++){
  int x=k-(int)A.JOFR1;
  ui8_oc_count=0;
  assert(tick(x,0)==(k<=16||k>=4079||x>989||x< -989));
  assert(i16_ph1_current==(j==2?-x:x));
  assert(i16_ph2_current==(j==3?-x:0));
  int y=k-(int)B.JOFR1;
  ui8_oc_count=0;
  assert(tick(0,y)==(k<=16||k>=4079||y>989||y< -989));
  assert(i16_ph1_current==(j==2?-y:0));
  assert(i16_ph2_current==(j==3?-y:y));
 }
 ui8_oc_count=0;
 for(int k=0;k<10;k++)assert(!tick(989,-494));
 assert(tick(990,-495)); assert(tick(-990,495)); assert(!tick(973,-486));
 assert(!tick(0,0));
 assert(tick(-495,-495));assert(!tick(-494,-495));
 assert(!tick(400,-200));
 assert(tick(600,500)); /* reconstructed third phase, both samples in range */
 assert(tick(-996,0)); /* one sampled phase at the rail */
 assert(tick(-996,-1046)); /* both sampled phases at the rail */
}
puts("ADC: all 24576 channel cases, direct and reconstructed OC boundaries OK");}
"""
Path("rail.c").write_text(src)
sp.run(['zig','cc','-O1','-fsanitize=undefined','rail.c','-o','rail.exe'],check=True)
sp.run(['./rail.exe'],check=True)
