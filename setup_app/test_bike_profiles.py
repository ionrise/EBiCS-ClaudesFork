"""Offline profile regression tests. No controller, compiler or GUI required."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from bike_profiles import Profiles
import ebics_core
import kunteng_core


class ProfileTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for backend, name in [(ebics_core, "bike"), (kunteng_core, "kt")]:
            ctx = patch.multiple(backend, APP_DIR=root, SETTINGS_FILE=root / (name + ".json"))
            ctx.start()
            self.addCleanup(ctx.stop)
            backend.save_settings(backend.default_settings())
        self.ls = Profiles(ebics_core, "lishui")
        self.kt = Profiles(kunteng_core, "kunteng")

    def test_isolation_and_restart(self):
        original = ebics_core.SETTINGS_FILE.read_bytes()
        for store in [self.kt, self.ls]:
            settings = store.resume()
            store.create("City", settings)
            store.rename("City 2")
            settings["speed_limit"] = 20
            store.save(settings)
            restored = Profiles(store.backend, store.kind)
            self.assertEqual(restored.resume()["speed_limit"], 20)
            self.assertEqual(restored.name, "City 2")
            self.assertFalse(store.path("City").exists())
        self.assertNotEqual(self.ls.path("City 2"), self.kt.path("City 2"))
        self.assertEqual(original, ebics_core.SETTINGS_FILE.read_bytes())

    def test_reject_invalid_names_and_foreign_settings(self):
        settings = self.ls.resume()
        self.ls.create("Road", settings)
        for name in ("ROAD", "Original", "", " X", "X.", "../x", "NUL", "a:b"):
            with self.assertRaises(ValueError):
                self.ls.create(name, settings)
        with self.assertRaises(ValueError):
            self.ls.create("Bad", self.kt.resume())
        self.assertEqual(self.ls.names(), ["Original", "Road"])

    def test_failed_write_preserves_old_profile(self):
        self.ls.create("Road", self.ls.resume())
        file = self.ls.path("Road")
        before = file.read_bytes()
        with patch.object(Path, "replace", side_effect=PermissionError):
            with self.assertRaises(PermissionError):
                self.ls.save({"speed_limit": 30})
        self.assertEqual(file.read_bytes(), before)

    def test_invalid_file_is_not_overwritten(self):
        self.ls.create("Road", self.ls.resume())
        file = self.ls.path("Road")
        file.write_text("{", encoding="utf-8")
        with self.assertRaises(ValueError):
            Profiles(ebics_core, "lishui").resume()
        self.assertEqual(file.read_text(), "{")


if __name__ == "__main__":
    unittest.main()
