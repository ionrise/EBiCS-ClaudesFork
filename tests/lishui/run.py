"""Offline only. Compile extracts of the checked-in drive code with Zig and UBSan."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    (root / "Src").mkdir()
    for part in (here.parent.parent / "Src").glob("ionrise_hall*.inc"):
        shutil.copy2(part, root / "Src")
    shutil.copy2(here.parent.parent / "Src" / "main.c", root / "Src" / "main.c")
    for test in here.iterdir():
        if test.suffix in (".py", ".c") and test.name != "run.py":
            shutil.copy2(test, root)
    shutil.copy2(here.parent.parent / "ionrise/ionproto.h", root)
    subprocess.run([sys.executable, "guards.py"], check=True, cwd=root)
    subprocess.run([sys.executable, "checkCoast.py"], check=True, cwd=root)
    subprocess.run([sys.executable, "weakening.py"], check=True, cwd=root)

subprocess.run([sys.executable, here / "dpwm_parity.py"], check=True)
