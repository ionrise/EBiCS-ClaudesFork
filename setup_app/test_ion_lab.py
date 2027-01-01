"""Offline checks for the Lishui diagnostics. No ST-Link required."""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import ion_lab as lab


class LabTests(unittest.TestCase):
    def test_fw_speed_block(self):
        import controller_read
        core = lab.core
        s = core.default_settings()
        s.update(fw_erpm=15000,fw_current_a=5)
        block = core.settings_block(s)
        self.assertEqual(len(block),256)
        self.assertEqual(struct.unpack_from("<III",block,188),(0,0,15000))
        self.assertEqual(controller_read.unpack(block,s,38,False)["fw_erpm"],15000)
        self.assertTrue(core.check_settings(dict(s,fw_erpm=60001)))
        self.assertIn("RPM limit", core.FIELD_BY_KEY["fw_erpm"][1])
        self.assertEqual(core.FIELD_BY_KEY["fw_erpm"][5], "eRPM")

    def test_battery_adc_window(self):
        core = lab.core
        for cells, full in ((13, 54600), (14, 58800), (10, 42000)):
            lo, hi = core.battery_adc_window(full, 25)
            counts = full // 25
            self.assertGreaterEqual(counts, lo)
            self.assertLessEqual(counts, hi)
            self.assertLess(hi, 4095)
            s = dict(core.default_settings(), display="IONRISE", sensorless=False, battery=cells)
            self.assertFalse(core.check_settings(s))
        lo, hi = core.battery_adc_window(54600, 25)
        self.assertFalse(lo <= 0 <= hi)
        self.assertFalse(lo <= 4000 <= hi)
        self.assertTrue(core.check_settings(dict(core.default_settings(), cal_v=10, battery=13)))

    def test_fw_speed_and_vector(self):
        def command(hz,fw=200,d=0,voltage=0):
            x = lab.ms.Firmware(737,18000,fw_current_max=fw)
            x.guard,x.fw_erpm,x.dth = True,15000,round(hz*lab.ms.TS*2**32)
            x.i_d,x.i_q_setpoint,x.u_demand16 = d,737,voltage*16
            x.runPIcontrol()
            return x.pi_iq.setpoint
        for sign in (-1,1):
            self.assertEqual(command(sign*250),0)
            self.assertTrue(0 < command(sign*235) < 737)
            self.assertEqual(command(sign*250,0),0)
            self.assertEqual(command(100,0,sign*750),0)
            self.assertLessEqual(command(100,0,sign*600)**2+600**2,737**2)
        self.assertEqual(command(200,0,0,1980),0)
        x = lab.ms.Firmware(737,18000,fw_current_max=0)
        x.guard,x.fw_erpm,x.dth = True,0,round(250*lab.ms.TS*2**32)
        x.i_d,x.i_q_setpoint,x.u_demand16 = 0,737,0
        x.runPIcontrol()
        self.assertEqual(x.pi_iq.setpoint,737)

    def test_free_wheel_speed_limit(self):
        for rpm in (6000,15000,18000):
            rows,_,trip = lab.run376(True,fw_settings=dict(fw_current_max=132,fw_erpm=rpm))
            self.assertIsNone(trip)
            self.assertLessEqual(max(x["Hz"]*60 for x in rows),rpm)
            self.assertGreater(rows[-1]["Hz"]*60,.9*rpm)

    def test_last_trip(self):
        self.assertAlmostEqual(lab.scope376()[1],375.73,places=1)
        for free in (False,True):
            old,_,trip = lab.run376(free,False)
            self.assertIsNotNone(trip)
            self.assertAlmostEqual(old[-1]["Hz"],360,delta=2)
            self.assertEqual(old[-1]["cause"],"Peak")
            self.assertLessEqual(max(r["ADC"] for r in old[:-1]),989*.038)
            self.assertGreater(old[-1]["ADC"],989*.038)
            new,_,trip = lab.run376(free,True)
            self.assertIsNone(trip)
            self.assertLessEqual(max(x["ADC"] for x in new),989*.038)
            if free:
                self.assertLess(max(x["vector"] for x in new),28)
                self.assertLess(new[-1]["Hz"],310)
            else:
                self.assertAlmostEqual(new[-1]["Hz"],376)
                self.assertEqual(new[-1]["command"],0)
                # Reproduce the physical limit. No OC is insufficient for acceptance.
                self.assertGreater(new[-1]["vector"],28)

    def test_scope_ripple(self):
        self.assertEqual(len(lab.trip_ripple()),456)
        old,_,trip = lab.simulate(lab.TRIP107,28,18,replay=True,legacy=True)
        self.assertIsNotNone(trip)
        self.assertGreater(old[-1]['ADC'],989*.038)
        self.assertTrue(old[-1]['cause'])
        for bus in (33.8,36.4):
            new,g,trip = lab.simulate(dict(lab.TRIP107,V=bus),28,18,replay=True)
            self.assertEqual(g,(107,6))
            self.assertIsNone(trip)
            self.assertEqual(len(new),456)
            self.assertLess(max(x['phase'] for x in new),30)

    def test_tracker_wrap(self):
        for rate in (-83000000,83000000):
            t = lab.AngleTracker(0,rate)
            for i in range(1,201):
                raw = lab.ms.wrap32(rate*i)
                self.assertEqual(t.update(raw),raw)

    def test_trace(self):
        rows = lab.read_csv(Path(__file__).with_name("trip1.csv"),8,38)
        self.assertEqual(len(rows),256)
        self.assertEqual(rows[64]["ms"],0)
        self.assertEqual(rows[63]["hall"],3)
        self.assertAlmostEqual(rows[63]["Iq"],9.31)
        with tempfile.TemporaryDirectory() as d:
            file = Path(d)/"roundtrip.csv"
            lab.save_csv(file,rows)
            self.assertEqual(lab.read_csv(file,1,1),rows)

    def test_ring(self):
        buf = bytearray(2048)
        struct.pack_into("<hhhh",buf,8*2,42,-7,0x1380,-16384)
        row = lab.decode(buf,194,True)[64]
        self.assertEqual([row[k] for k in lab.FIELDS],[0,42,-7,1,3,100,-90])
        self.assertEqual(lab.decode(buf,194,False)[64]["u_q"],0x1380)

    def test_missing_scope(self):
        with patch.object(lab.core, "read_symbols", return_value={"MS": (0x20000000, 64)}), patch.object(lab, "verify"):
            label, rate, rows, trips = lab.acquire(object(), 0, 8, 38)
        self.assertEqual(label, "Oscilloscope is not in this firmware")
        self.assertEqual((rate, rows, trips), (8, None, []))

    def test_phase_text_without_melody(self):
        hall = {"display": "IONRISE", "sensorless": False, "melody_pct": 0}
        other = {"display": "KM5S", "sensorless": False, "melody_pct": 0}
        self.assertEqual(lab.core.phase_fault_text(0, hall), "OK")
        self.assertEqual(lab.core.phase_fault_text(0, other), "not tested (melody off)")

    def test_partial(self):
        base = 0x20000000
        fields = {"ui8_scope_state":b"\x02", "ui8_scope_cause":b"\x03",
                  "ui8_scope_decim":b"\x08","ui8_scope_cmd":b"\0",
                  "ui16_scope_pos":struct.pack("<H",2),"ui16_scope_post":struct.pack("<H",191),
                  "i16_scope":bytes(8)+struct.pack("<hhhh",9,-9,0,0)+bytes(2032)}
        symbols,mem = {},{}
        for key,data in fields.items():
            symbols[key] = (base,len(data))
            mem.update({base+i:b for i,b in enumerate(data)})
            base += len(data)
        class Link:
            def read(self,regions):
                return mem
        with patch.object(lab.core,"read_symbols",return_value=symbols), patch.object(lab,"verify"):
            _,rate,rows,_ = lab.acquire(Link(),0,1,38)
            self.assertEqual((rate,len(rows),rows[-1]["i_q"],rows[-1]["sample"]),(8,65,9,0))

    def test_step_and_angle(self):
        v = dict(V=33.2,R=55,L=71,Flux=10.46,Kp=110,Ki=6,Ramp=300,A=10,Hz=120,Angle=0)
        rows,g,trip = lab.simulate(v,28,18)
        self.assertEqual(g,(110,6))
        self.assertIsNone(trip)
        self.assertAlmostEqual(rows[-1]['Iq'],10,delta=.5)
        self.assertAlmostEqual(rows[-1]["limit"],37.582)
        v["Angle"] = 60
        rows,g,trip = lab.simulate(v,28,18,auto=True)
        self.assertEqual(g,(135,6))
        self.assertTrue(0 < trip < 2)
        self.assertGreater(rows[-1]['ADC'],rows[-1]['limit'])
        self.assertLessEqual(max(x['ADC'] for x in rows[:-1]),rows[-1]['limit'])


    def test_voltage_limit(self):
        v=dict(V=33.2,R=55,L=71,Flux=10.46,Kp=106,Ki=5,Ramp=300,A=10,Hz=500,Angle=0)
        need,avail,hz=lab.operating_point(v)
        self.assertAlmostEqual(need,33.485,places=2)
        self.assertAlmostEqual(avail,18.912,places=2)
        self.assertAlmostEqual(hz,278.766,places=2)
        for auto in (False,True):
            rows,g,trip=lab.simulate(v,28,18,auto,42)
            self.assertLess(trip,0)
            self.assertGreater(len(rows),4)
            self.assertEqual(g,(107,5) if auto else (106,5))
        v["Hz"]=int(.95*hz)
        rows,g,trip=lab.simulate(v,28,18,True,42)
        self.assertIsNone(trip)
        self.assertAlmostEqual(rows[-1]["Iq"],10,delta=.6)
        v.update(V=42,Hz=120)
        self.assertEqual(lab.simulate(v,28,18,True,42)[1],g)
        v.update(V=72,Hz=500)
        rows,g,trip=lab.simulate(v,28,18,True,42)
        self.assertEqual(g,(62,3))
        self.assertIsNone(trip)


if __name__ == "__main__":
    unittest.main()
