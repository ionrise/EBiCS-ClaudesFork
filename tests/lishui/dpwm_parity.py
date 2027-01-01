"""Compile production PWM code and compare all test vectors against Python."""
from pathlib import Path
import math,subprocess,tempfile,sys
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/"tools"))
import motor_sim as ms
text=(root/"Src/FOC.c").read_text("latin1")
start=text.index("void svpwm(q31_t q31_u_alpha, q31_t q31_u_beta)\t{")
fn=text[start:text.index(chr(10)+"}",start)+2]
c="""
#define _T 2028
#define _SQRT3 28
#define TRIGGER_DEFAULT 2020
#define ADC_DUR 250
#define HALL_DPWMMIN 1
#include "hall_dpwm.h"
#include <stdio.h>
typedef int32_t q31_t;
uint16_t switchtime[3];
unsigned q;
void hall_scale_voltage(unsigned value){q=value;}
"""+fn+"""
int main(void){
 int a,b;
 while(scanf("%d%d",&a,&b)==2){
    q=32768; svpwm(a,b);
    printf("%u %u %u %u\\n",switchtime[0],switchtime[1],switchtime[2],q);
 }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)
    (path/"p.c").write_text(c)
    subprocess.run(["zig","cc","-O1","-fsanitize=undefined","-fno-sanitize-recover=all","-I",root/"Inc","p.c","-o","p.exe"],cwd=path,check=True)
    inputs=[(round(r*math.cos(j*math.pi/7200)),round(r*math.sin(j*math.pi/7200))) for j in range(14400) for r in (0,1,100,1700,1800,1900,1928,2000)]
    log=subprocess.check_output([path/"p.exe"],input="".join(f"{a} {b}\n" for a,b in inputs),text=True)
    f=ms.Firmware(973)
    assert len(log.splitlines())==len(inputs)
    for (x,y),line in zip(inputs,log.splitlines()):
        f.svpwm(x,y)
        timers,q=ms.hall_dpwm(f.st_raw)
        assert [*timers,q]==list(map(int,line.split()))
        lo,mid,hi=sorted(timers)
        assert 0<=lo<=mid<=1770 and hi<=1926 and (lo==0 or lo==hi)
    print("PASS",len(inputs),"C / Python DPWMMIN vectors with ADC window")
