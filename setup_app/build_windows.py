"""Build with python setup_app/build_windows.py after installing pyinstaller pillow pyusb libusb-package."""
from pathlib import Path
import subprocess
import sys
import tempfile
from PIL import Image

app = Path(__file__).resolve().parent
root = app.parent
with tempfile.TemporaryDirectory(prefix="IonRise-") as tmp:
    icon = Path(tmp) / "ionrise.ico"
    with Image.open(app / "ionrise_icon.png") as im:
        im.save(icon, format="ICO")
    subprocess.run([sys.executable, "-m", "PyInstaller", "--onefile", "--windowed",
                    "--noconfirm", "--noupx", "--name", "IonRiseSetApp",
                    "--paths", str(root / "tools"), "--add-data", str(app / "trip1.csv") + ";.",
                    "--add-data", str(app / "trip107.csv") + ";.",
                    "--add-data", str(app / "trip376.csv") + ";.",
                    "--paths", str(root / "kunteng"), "--paths", str(app),
                    "--collect-all", "libusb_package", "--hidden-import", "usb.backend.libusb1",
                    "--add-data", str(app / "ionrise*.png") + ";.", "--icon", str(icon),
                    "--distpath", tmp, "--workpath", tmp, "--specpath", tmp,
                    str(app / "windows_entry.py")], check=True, cwd=root)

    # Keep the working application in place if Windows has it open.
    built = Path(tmp) / "IonRiseSetApp.exe"
    import shutil
    staged = root / "IonRiseSetApp-staged.exe"
    shutil.copyfile(built, staged)
    try:
        staged.replace(root / "IonRiseSetApp.exe")
    except PermissionError:
        print("Previous version in use. New executable at", staged)
