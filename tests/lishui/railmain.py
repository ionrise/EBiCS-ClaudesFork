"""Regular main.c path: rail trip and reconstructed third phase."""
from pathlib import Path
import subprocess as sp

s = Path("Src/main.c").read_text("latin1")
start = s.index("int16_t i16_raw1 = (int16_t) ADC1->JDR1")
end = s.index("CLEAR_BIT(TIM1->BDTR", start)
body = s[start:end]
src = r"""
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
struct { uint32_t JDR1, JOFR1; } A, B;
#define ADC1 (&A)
#define ADC2 (&B)
#define READ_BIT(a, b) 1
int16_t i16_ph1_current, i16_ph2_current, i16_oc_limit = 989;
uint8_t ui8_oc_count;
int tick(int a, int b) {
    A.JDR1 = (uint16_t)a; B.JDR1 = (uint16_t)b;
    i16_ph1_current = a; i16_ph2_current = b;
""" + body + r"""
    return 1;
    }} else ui8_oc_count = 0;
    return 0;
}
int main(void) {
    A.JOFR1 = 1024; B.JOFR1 = 1024;
    assert(!tick(400, -200));
    assert(tick(600, 500));
    assert(tick(-1008, 0));
    assert(tick(-1008, -1008));
    assert(!tick(-900, 400));
    puts("main.c rail trip and reconstructed third phase OK");
}
"""
Path("railmain.c").write_text(src)
sp.run(["zig", "cc", "-O1", "-fsanitize=undefined", "railmain.c", "-o", "railmain.exe"], check=True)
sp.run(["./railmain.exe"], check=True)
