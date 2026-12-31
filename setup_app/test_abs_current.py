"""Absolute max current: settings block offset, bounds and readback."""
import struct
import unittest

import controller_read as cr
import ebics_core as core


class AbsCurrentTests(unittest.TestCase):
    def test_block_offset_and_crc(self):
        s = dict(core.default_settings(), abs_current_a=22.5, phase_current_a=15.0, battery_current_a=15.0)
        block = core.settings_block(s)
        self.assertEqual(len(block), 256)
        self.assertEqual(struct.unpack_from("<i", block, 200)[0], 22500)
        self.assertEqual(block[204:252], bytes(48))
        read = cr.unpack(block, core.default_settings(), 38, False)
        self.assertEqual(read["abs_current_a"], 22.5)
        self.assertEqual(core.settings_block(read), block)

    def test_bounds(self):
        s = core.default_settings()
        self.assertFalse(core.check_settings(s))
        self.assertTrue(core.check_settings(dict(s, abs_current_a=4.9)))
        self.assertTrue(core.check_settings(dict(s, abs_current_a=60.1)))
        self.assertTrue(core.check_settings(dict(s, phase_current_a=20.0, abs_current_a=15.0)))
        self.assertIn("ABS_CURRENT_MAX_MA", core.generate_config_h(s))

    def test_unset_zero_reads_as_board_default(self):
        s = core.default_settings()
        block = bytearray(core.settings_block(s))
        struct.pack_into("<i", block, 200, 0)
        import zlib
        block[252:] = struct.pack("<I", zlib.crc32(block[:252]) & 0xFFFFFFFF)
        read = cr.unpack(bytes(block), s, 38, False)
        self.assertEqual(read["abs_current_a"], 60.0)


if __name__ == "__main__":
    unittest.main()
