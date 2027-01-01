"""Per-controller local profiles. The original JSON stays available as Original."""
import json
from pathlib import Path
import tempfile


def atomic(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as out:
        tmp = Path(out.name)
    try:
        tmp.write_text(text, encoding="utf-8")
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


class Profiles:
    original = "Original"

    def __init__(self, backend, kind):
        self.backend = backend
        self.kind = kind
        self.folder = backend.APP_DIR / "profiles" / kind
        self.marker = self.folder / "active.txt"
        self.name = self.original

    def names(self):
        return [self.original] + sorted((p.stem for p in self.folder.glob("*.json")
                                       if p.is_file() and not p.is_symlink()), key=str.casefold)

    def path(self, name):
        if name == self.original:
            return self.backend.SETTINGS_FILE
        if (not name or len(name) > 48 or name.strip(" .") != name
                or any(c in '<>:"/\\|?*' or ord(c) < 32 for c in name)
                or Path(name + ".json").is_reserved()):
            raise ValueError("Use 1 to 48 characters and a valid Windows file name.")
        p = self.folder / (name + ".json")
        if p.is_symlink():
            raise ValueError("Profile links are not supported.")
        return p

    def validate(self, data):
        if not isinstance(data, dict) or ("controller" if self.kind == "kunteng" else "display") not in data:
            raise ValueError("Choose a profile for this controller type.")
        s = self.backend.default_settings()
        s.update(data)
        if self.kind == "kunteng":
            s = self.backend.migrate_settings(s)
            if s["controller"] not in [x[1] for x in self.backend.CHOICES["controller"]]:
                raise ValueError("Unknown controller.")
        elif s["display"] not in [d[0] for d in self.backend.DISPLAYS]:
            raise ValueError("Unknown display.")
        errors = self.backend.check_settings(s)
        if errors:
            raise ValueError("\n".join(errors))
        return s

    def compatible_copy(self, data):
        """Return a validated migration proposal without changing a file or selection."""
        if self.kind != "lishui" or not isinstance(data,dict) or not self.backend.hall_ion(data):
            return None
        candidate=dict(data)
        changes=[]
        for key,label,top in (("fw_erpm","Electrical RPM",30000),("fw_current_a","Weakening A",12),
                              ("fw_battery_a","Battery A during weakening",10)):
            if float(candidate.get(key,0))>top:
                changes.append(f"{label}  {candidate[key]} → {top}")
                candidate[key]=top
        if int(candidate.get("fw_ramp_ms",500))<500:
            changes.append(f"Ramp (ms)  {candidate['fw_ramp_ms']} → 500")
            candidate["fw_ramp_ms"]=500
        return (self.validate(candidate),changes) if changes else None

    def load(self, name):
        if name == self.original:
            return self.backend.load_settings()
        return self.validate(json.loads(self.path(name).read_text(encoding="utf-8")))

    def resume(self):
        if self.marker.exists():
            name = self.marker.read_text(encoding="utf-8")
            settings = self.load(name)
            self.name = name
            return settings
        return self.load(self.original)

    def activate(self, name):
        atomic(self.marker, name)
        self.name = name

    def save(self, data):
        atomic(self.path(self.name), json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False))

    def unused(self, name):
        p = self.path(name)
        if name.casefold() in {n.casefold() for n in self.names()} or p.exists():
            raise ValueError("That name is already in use.")
        return p

    def create(self, name, data):
        target = self.unused(name)
        s = self.validate(data)
        text = json.dumps(s, indent=2, ensure_ascii=False, allow_nan=False)
        self.folder.mkdir(parents=True, exist_ok=True)
        with target.open("x", encoding="utf-8") as out:
            out.write(text)
        self.activate(name)
        return s

    def rename(self, name):
        if self.name == self.original:
            raise ValueError("Use Save as to copy the original profile.")
        src, dst = self.path(self.name), self.unused(name)
        src.rename(dst)
        try:
            self.activate(name)
        except OSError:
            dst.rename(src)
            raise
