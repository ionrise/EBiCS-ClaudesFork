"""Cross-check source-level protection and profile handling without a probe."""
import json
from pathlib import Path
import tempfile
import unittest
import subprocess as sp
import ion_lab as lab
from bike_profiles import Profiles

ROOT=Path(__file__).resolve().parents[1]
def profile():
    return dict(lab.core.default_settings(),display="IONRISE",sensorless=False,
                phase_current_a=36.974,battery_current_a=18,gear_ratio=100,cal_i="38LL<<8",
                fw_current_a=12,fw_battery_a=10,fw_erpm=30000,fw_ramp_ms=500,fw_voltage_pct=90)

class HallTests(unittest.TestCase):
    def test_real_interrupt(self):
        src=(ROOT/"Src/ionrise_hall_main.inc").read_text("latin1")
        start=src.index("// Keep both physical")
        logic=src[start:src.index("CLEAR_BIT(TIM1->BDTR",start)]
        rail=(ROOT/"tests/lishui/railtest37.py").read_text()
        # Same mocked peripherals as the board tests, actual ADC and trip expressions.
        stub=rail.split('src="""',1)[1].split('"""',1)[0]
        code=stub+logic+"""return 1;}}else ui8_oc_count=0;}return 0;}
int main(void){
 int j,x,y,cap,prior;
 while(scanf("%d%d%d%d%d",&j,&x,&y,&cap,&prior)==5){
  A.JOFR1=j==2?1061:1011;B.JOFR1=j==3?1061:1040;
  MS.char_dyn_adc_state=j;ui8_oc_count=prior;
  int i16_oc_calc=cap*3/2;
  i16_oc_limit=i16_oc_calc<500?500:i16_oc_calc>989?989:i16_oc_calc;
  int trip=tick(x,y);
  printf("%d %d %d\\n",i16_ph1_current,i16_ph2_current,trip);
 }
}"""
        cases=[];expected=[]
        for j,switch in enumerate([(0,0,1),(1,0,0),(0,1,0)],1):
            for cap in (250,400,659,973):
                for prior in (0,3):
                    for raw in range(4096):
                        x=raw-lab.OFFSETS[2 if j==2 else 0]
                        y=-(x//2) if raw%2 else 150
                        a,b= (-x-y if j==2 else x),(-x-y if j==3 else y)
                        currents=[-.038*t for t in (a,b,-a-b)]
                        i,k,rail,channel=lab.board_sample(currents,switch)
                        self.assertEqual(channel,j)
                        _,cause=lab.oc_step(max(abs(i),abs(k),abs(i+k)),rail,cap,prior,min(989,max(500,cap*3//2)))
                        # Hardware clamps the physical pair before the ISR reads JDR.
                        y=max(y,-lab.OFFSETS[2 if j==3 else 1])
                        cases.append(f"{j} {x} {y} {cap} {prior}")
                        expected.append(f"{i} {k} {int(bool(cause))}")
        with tempfile.TemporaryDirectory() as tmp:
            tmp=Path(tmp)
            (tmp/"main.c").write_text(code)
            sp.run(["zig","cc","-O1","-fsanitize=undefined","main.c","-o","check.exe"],cwd=tmp,check=True)
            data=sp.check_output([str(tmp/"check.exe")],input="\n".join(cases),text=True)
            self.assertEqual(data.splitlines(),expected)

    def test_single_sample_trip(self):
        self.assertEqual(lab.oc_step(600,False,400,0,600)[1],"")
        self.assertEqual(lab.oc_step(601,False,400,0,600)[1],"Peak")
        self.assertEqual(lab.oc_step(989,False,973,0)[1],"")
        self.assertEqual(lab.oc_step(990,False,973,0)[1],"Peak")
        self.assertEqual(lab.oc_step(0,True,973,0)[1],"ADC rail")
        for raw in (16,17,4078,4079):
            b=(1040-raw)*.038
            self.assertEqual(lab.board_sample([0,b,-b],[0,0,1])[2],raw in (16,4079))

    def test_audit_regressions(self):
        for hz in (300,340):
            v=dict(lab.TRIP107,V=36,Hz=hz,A=30,Angle=15)
            rows,_,trip=lab.simulate(v,36.974,18,options=lab.board_options(profile()))
            self.assertIsNotNone(trip)
            self.assertTrue(rows[-1]["cause"])
            self.assertTrue(all(not r["cause"] for r in rows[:-1]))

    def test_no_hall_scan_finishes(self):
        src=(ROOT/"Src/ionrise_hall_main.inc").read_text("latin1")
        sweep=src[src.index("static void autodetect_sweep"):src.index("void autodetect()")]
        self.assertIn("seen && i-last>180", sweep)
        self.assertNotIn("learn_abort() || i-last>180", sweep)
        self.assertIn("ui8_setup_progress = 99", src)

    def test_learning_faults(self):
        import controller_read as cr
        snap=dict(ui8_setup_state=4,ui8_setup_progress=99,ui8_setup_no_halls=1,
                  ui8_setup_halls_found=0,ui8_setup_halls_found_bwd=0,ui8_overcurrent=0,
                  ui8_phase_fault=0,ui8_throttle_fault=0,ui8_oc_trips=0,ui8_pid_state=0,brake_flag=0,
                  **{"MS.i_q_setpoint":0})
        self.assertTrue(cr.no_halls(snap))
        self.assertTrue(cr.no_halls(dict(snap, ui8_setup_progress=74)))
        self.assertFalse(cr.no_halls(dict(snap, ui8_setup_progress=10)))
        snap["drive_fault"]=5
        self.assertFalse(cr.no_halls(snap))
        self.assertIn("STOP",cr.learn_reason(snap))
        snap["ui8_overcurrent"]=1
        self.assertIn("Overcurrent",cr.learn_reason(snap))

    def test_profile_copy(self):
        store=Profiles(lab.core,"lishui")
        with tempfile.TemporaryDirectory() as tmp:
            store.folder=Path(tmp)
            store.marker=store.folder/"active.txt"
            s=dict(profile(),fw_erpm=32709,fw_current_a=0)
            original=json.dumps(s)
            store.path("old").write_text(original)
            new,changes=store.compatible_copy(s)
            self.assertEqual(len(changes),1)
            self.assertFalse(store.marker.exists())
            store.create("new",new)
            self.assertEqual(store.load("new")["fw_erpm"],30000)
            self.assertEqual(store.load("new")["fw_current_a"],0)
            self.assertEqual(store.path("old").read_text(),original)
            self.assertIsNone(store.compatible_copy(new))

    def test_profile_and_reapply(self):
        s=profile()
        self.assertEqual(lab.board_options(s),dict(trip=989,fw_current_max=315,fw_battery_ma=10000,
                         fw_ramp_ms=500,fw_pct=90,fw_erpm=30000))
        rows,g,trip=lab.run376(True,profile=s,inputs=lab.TRIP376,reapply=True)
        self.assertIsNone(trip)
        self.assertEqual(g,(107,6))
        self.assertAlmostEqual(max(r["weakening"] for r in rows),11.97)
        self.assertLess(max(r["Hz"] for r in rows),500)
        middle=len(rows)//2
        self.assertTrue(all(r["command"]==0 for r in rows[middle+10:middle+1500]))
        self.assertGreater(max(r["command"] for r in rows[middle+2000:]),0)
        opts=lab.board_options(dict(s,fw_current_a=0,fw_erpm=12000))
        x=lab.setup_model(973,18000,36,opts)
        x.guard=True;x.i_q_setpoint=973;x.dth=round(210*lab.ms.TS*2**32)
        x.runPIcontrol()
        self.assertEqual(x.pi_iq.setpoint,0)
        x.dth=0;x.runPIcontrol()
        self.assertEqual(x.pi_iq.setpoint,789)
