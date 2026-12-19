"""Offline checks for the Lishui diagnostics. No ST-Link required."""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import ion_lab as lab


class LabTests(unittest.TestCase):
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
        self.assertAlmostEqual(rows[-1]["limit"],41.99)
        v["Angle"] = 60
        rows,g,trip = lab.simulate(v,28,18,auto=True)
        self.assertEqual(g,(135,6))
        self.assertTrue(0 < trip < 2)
        self.assertTrue(all(x['ADC']>x['limit'] for x in rows[-4:]))
        self.assertLessEqual(rows[-5]['ADC'],rows[-5]['limit'])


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
