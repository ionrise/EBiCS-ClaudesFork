"""Max phase current (trip): settings block offset, bounds and readback."""
import struct
import unittest
import zlib

import controller_read as cr
import ebics_core as core


class PhaseTripTests(unittest.TestCase):
    def test_block_offset_and_crc(self):
        s = dict(core.default_settings(), abs_current_a=48.0, phase_current_a=15.0, battery_current_a=15.0)
        block = core.settings_block(s)
        self.assertEqual(struct.unpack_from("<i", block, 200)[0], 48000)
        read = cr.unpack(block, core.default_settings(), 38, False)
        self.assertEqual(read["abs_current_a"], 48.0)
        self.assertEqual(core.settings_block(read), block)

    def test_bounds(self):
        s = core.default_settings()
        self.assertFalse(core.check_settings(s))
        self.assertTrue(core.check_settings(dict(s, abs_current_a=10.0, phase_current_a=15.0)))
        self.assertTrue(core.check_settings(dict(s, abs_current_a=80.0)))
        hall = dict(s, display="IONRISE", sensorless=False, abs_current_a=48.0)
        self.assertTrue(core.check_settings(hall))
        self.assertAlmostEqual(core.phase_trip_max_a(hall), 989 * 38 / 1000)
        self.assertIn("PHASE_TRIP_MA", core.generate_config_h(s))

    def test_unset_zero_reads_as_default(self):
        s = core.default_settings()
        block = bytearray(core.settings_block(s))
        struct.pack_into("<i", block, 200, 0)
        block[252:] = struct.pack("<I", zlib.crc32(block[:252]) & 0xFFFFFFFF)
        read = cr.unpack(bytes(block), s, 38, False)
        self.assertEqual(read["abs_current_a"], 48.0)


if __name__ == "__main__":
    unittest.main()
