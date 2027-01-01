"""Windows executable entry point. --self-test never connects to a controller."""
import sys
import traceback
from pathlib import Path


def check():
    import json
    import ebics_setup as ui
    import libusb_package
    app = ui.App()
    app.withdraw()
    try:
        app.update_idletasks()
        assert app.chooser and app._icon and app._image("ionrise_logo.png") and app._image("ionrise_logo_white.png")
        root = Path(sys.executable).resolve().parent
        assert ui.core.REPO == root == ui.kt.REPO
        assert Path(ui.kt.fw_build.HERE) == root / "kunteng"
        assert (root / "make/makefile").is_file()
        assert ui.kt.pyusb_ok() and libusb_package.get_libusb1_backend()
        ui.kt.load_settings()
        profiles = ui.Profiles(ui.core, "lishui")
        cfg = profiles.resume()
        app.core, app.kind, app.settings, app.profiles = ui.core, "lishui", cfg, profiles
        page = ui.SettingsPage(app, app)
        page.on_show()
        assert page.profile_box.get() == profiles.name
        assert "sensorless" not in page.vars and page.read_btn.winfo_exists()
        assert [page.nb.tab(t,"text") for t in page.nb.tabs()] == ["Basic", "Advanced"]
        assert "Field weakening" in page.groups["Advanced"].get_children()
        for kind, backend in (("lishui", ui.core), ("kunteng", ui.kt)):
            keys = [k for groups in page.GROUPS[kind].values() for group in groups.values() for k in group.split()]
            assert sorted(keys) == sorted(f[0] for f in backend.FIELDS if f[0] != "sensorless")
        assert "fw_erpm" in page.vars
        page.vars["fw_erpm"].set("30000")
        import struct
        test_cfg = cfg.copy()
        assert not ui.read_fields(page.vars, test_cfg, ui.core)
        assert struct.unpack_from("<I",ui.core.settings_block(test_cfg),196)[0] == 30000
        test_cfg.update(display="IONRISE",sensorless=False,cal_i="38LL<<8",fw_current_a=12,fw_battery_a=10)
        assert struct.unpack_from("<ii",ui.core.settings_block(test_cfg),160)==(315,10000)
        scope = ui.ScopePage(app, app)
        scope.action(4)
        assert len(scope.rows) == 256 and scope.rows[64]["ms"] == 0
        sim = ui.SimPage(app, app)
        import ion_lab
        values = {k: v for k, _, v, _, _ in sim.fields}
        result, gains, trip = ion_lab.simulate(values, 28, 18)
        assert result and trip is None
        # Exercise data binding and the actual plot callbacks offline.
        app.settings=dict(cfg,display="IONRISE",sensorless=False,cal_i="38LL<<8",
                          phase_current_a=36.974,battery_current_a=18,gear_ratio=100,
                          current_ramp_ms=300,manual_current_pi=True,p_iq="107",i_iq="6",
                          fw_current_a=12,fw_battery_a=10,fw_erpm=30000,fw_voltage_pct=90,fw_ramp_ms=500)
        app.bg=lambda job,done:done(job())
        sim.on_show()
        for k,v in ion_lab.TRIP376.items():
            sim.vars[k].set(str(v))
        sim.trip376("reapply")
        assert sim.rows and "Profile weakening" in sim.rows[0]
        for view in sim.view["values"]:
            sim.view.set(view)
            sim.display()
        assert "120 ms" in sim.note.cget("text")
        flash=ui.FlashPage(app,app)
        flash.on_show()
        assert "30000 eRPM" in flash.summary.cget("text")
        report = dict(reapply_samples=len(sim.rows),scope_samples=len(scope.rows), sim_samples=len(result), root=str(root), profile=profiles.name, display=cfg["display"], sensorless=cfg["sensorless"],
                      cube=ui.core.find_cube_cli(), tools=ui.core.find_toolchain(),
                      sdcc=ui.kt.find_compiler(), usb=True, gui=True)
        if ui.core.FLASHED_ELF.exists():
            report["symbols"] = len(ui.core.read_symbols())
        return json.dumps(report, default=str)
    finally:
        app.destroy()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        try:
            result = check()
        except Exception:
            result = traceback.format_exc()
        Path("IonRiseSetApp-test.log").write_text(result, encoding="utf-8")
        sys.exit(0 if result.startswith("{") else 1)
    import ebics_setup
    ebics_setup.main()
