# -*- mode: python ; coding: utf-8 -*-

from importlib.metadata import distribution
from pathlib import Path
import shutil
import subprocess
import sysconfig


scripts = Path(SPECPATH)
templates = ["arm_model.h.in", "arm_model.c.in", "arm_transmission.c.in"]
assets = [(str(scripts / name), ".") for name in templates]

# 随包保留解释器、科学计算库以及引导程序的许可文本
python_license = Path(sysconfig.get_path("stdlib")) / "LICENSE.txt"
assets.append((str(python_license), "licenses/python"))
for name in ("numpy", "scipy", "pyinstaller"):
    package = distribution(name)
    for path in package.files:
        if ".dist-info/" in str(path) and path.name.startswith(("LICENSE", "COPYING")):
            assets.append((str(package.locate_file(path)), f"licenses/{name}-{package.version}"))

analysis = Analysis(
    [str(scripts / "model_service.py")],
    datas=assets,
    hiddenimports=["mcu_export"],
    excludes=["matplotlib", "pyglet", "PIL", "IPython", "pytest", "tkinter", "readline"],
)
# 在 Debian 系构建机上附上收集到的系统动态库的版权说明
system_libs = [name for name, src, kind in analysis.binaries
               if kind == "BINARY" and src.startswith(("/lib/", "/usr/lib/"))]
if system_libs and shutil.which("dpkg-query"):
    packages = subprocess.run(
        ["dpkg-query", "--search", *[f"*/x86_64-linux-gnu/{name}" for name in system_libs]],
        capture_output=True, text=True,
    )
    for package in {line.split(":")[0] for line in packages.stdout.splitlines()}:
        notice = Path("/usr/share/doc") / package / "copyright"
        if notice.is_file():
            analysis.datas.append((f"licenses/{package}/copyright", str(notice), "DATA"))

archive = PYZ(analysis.pure)
service = EXE(
    archive, analysis.scripts, [],
    name="model_service", exclude_binaries=True, console=True, upx=False,
)
app = COLLECT(service, analysis.binaries, analysis.datas, name="backend", upx=False)
