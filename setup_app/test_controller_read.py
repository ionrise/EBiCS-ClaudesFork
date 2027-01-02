"""Read / automatic learning regressions using simulated SWD only."""
import unittest
from unittest.mock import patch, Mock

import controller_read as cr
import ebics_core as core


class ControllerTests(unittest.TestCase):
    def test_manual_pi(self):
        s = dict(core.default_settings(), display="IONRISE", abs_current_a=round(core.phase_trip_max_a({"display":"IONRISE","sensorless":False,"cal_i":"38LL<<8"}), 3), manual_current_pi=True,
                 p_iq="107", i_iq="6", p_id="107", i_id="6")
        self.assertIn("#define ION_MANUAL_PI 1", core.generate_config_h(s))
        read = cr.unpack(core.settings_block(s), s, 38, False)
        self.assertTrue(read["manual_current_pi"])
        self.assertEqual((read["p_iq"], read["i_id"]), ("107", "6"))
        self.assertTrue(core.check_settings(dict(s, i_id="7")))
        auto = dict(s, manual_current_pi=False)
        self.assertFalse(cr.unpack(core.settings_block(auto), s, 38, False)["manual_current_pi"])
        self.assertNotIn("ION_MANUAL_PI", core.generate_config_h(auto))

    def test_roundtrip(self):
        for sensorless in (False,True):
            s = core.default_settings()
            s.update(sensorless=sensorless,phase_current_a=28,voltage_min_v=30.5,
                     speed_temp_input=5,temp_on_wire=True,speed_on_wire=True,linear_regen=False,
                     assist_2_pct=32,reverse=True,current_ramp_ms=300,throttle=True)
            data = core.settings_block(s)
            new = cr.unpack(data,core.default_settings(),core.cal_i_ma(s["cal_i"]),sensorless)
            self.assertEqual(core.settings_block(new),data)
            self.assertEqual(new["sensorless"],sensorless)
            with self.assertRaises(ValueError):
                cr.unpack(data[:30]+bytes([data[30]^1])+data[31:],s,38,sensorless)

    def test_halls(self):
        clean = dict(ui8_setup_state=4,ui8_setup_progress=99,ui8_setup_no_halls=1,
                     ui8_setup_halls_found=0,ui8_setup_halls_found_bwd=0,ui8_overcurrent=0,
                     ui8_phase_fault=0,ui8_throttle_fault=0,ui8_oc_trips=0,ui8_pid_state=0,
                     brake_flag=0)
        clean["MS.i_q_setpoint"]=0
        self.assertTrue(cr.no_halls(clean))
        self.assertTrue(cr.no_halls(dict(clean, ui8_setup_progress=74)))
        self.assertFalse(cr.no_halls(dict(clean, ui8_setup_progress=10)))
        self.assertFalse(cr.no_halls(dict(clean, ui8_setup_progress=73)))
        for key in clean:
            partial = clean.copy()
            del partial[key]
            self.assertFalse(cr.no_halls(partial))
            self.assertFalse(cr.no_halls(dict(clean,**{key:clean[key]^1})))

    @patch.object(core.time,"sleep")
    @patch.object(core.shutil,"copy2")
    @patch.object(core,"build_firmware",return_value=True)
    def test_measure(self,build,copy,sleep):
        st = Mock()
        live = Mock()
        def load():
            live.syms = {"ui8_setup_cmd":(123,1)}
            return True
        live.load_symbols.side_effect=load
        idle = dict(ui32_setup_magic=core.SETUP_MAGIC,ui8_pid_state=0,ui8_setup_cmd=0,ui8_overcurrent=0,
                    ui8_phase_fault=0,brake_flag=0,ui8_oc_trips=0,ui8_throttle_fault=0)
        idle["MS.i_q_setpoint"]=0
        good = dict(idle,ui8_pid_state=4,i32_pid_r_mohm=55,i32_pid_l_uh=71,i32_pid_flux_uwb=10460,
                    i32_pid_obs_r=19,i32_pid_obs_l=3,i32_pid_obs_flux=2678)
        for snap,expect in [(good,True),(dict(good,ui8_oc_trips=1),False),
                            (dict(good,i32_pid_obs_flux=0),False),(dict(good,ui8_pid_state=5),False)]:
            st.write8.reset_mock()
            live.snapshot.side_effect=[idle,snap]
            result=core.measure_motor({},st,live,lambda x:None)
            self.assertEqual(isinstance(result,dict),expect)
            st.write8.assert_called_once_with(123,2)
            self.assertTrue(build.call_args.args[0]["sensorless"])
            self.assertTrue(build.call_args.args[0]["param_id"])
        st.write8.reset_mock()
        live.snapshot.side_effect=[dict(idle,brake_flag=1)]
        self.assertIsInstance(core.measure_motor({},st,live,lambda x:None),str)
        st.write8.assert_not_called()


if __name__ == "__main__":
    unittest.main()
