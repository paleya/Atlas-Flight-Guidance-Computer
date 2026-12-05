from importlib.metadata import distribution
from pathlib import Path
import sys

tools = Path(SPECPATH)
project = tools.parent
icon = str(tools / "atlas-package.ico")
data = [(str(project / "output/pdf/Firmware-Updates.pdf"), "."), (icon, "."),
        (str(Path(sys.base_prefix) / "LICENSE.txt"), "notices/Python")]
packager = distribution("PyInstaller")
for entry in packager.files or ():
    if entry.name == "COPYING.txt":
        data.append((str(packager.locate_file(entry)), "notices/PyInstaller"))
analysis = Analysis(
    [str(tools / "package_manager.py")],
    pathex=[str(tools)],
    datas=data,
)
app = EXE(
    PYZ(analysis.pure), analysis.scripts, [], exclude_binaries=True,
    name="Atlas-Package-Manager", icon=icon, console=False, upx=False,
)
bundle_name = "Atlas-Package-Manager"
COLLECT(app, analysis.binaries, analysis.datas, name=bundle_name, upx=False)

sys.path.insert(0, str(tools))
from package_files import write_zip
bundle = Path(DISTPATH) / bundle_name
write_zip(bundle.parent / f"{bundle_name}-Windows-x64.zip",
          ((p.relative_to(bundle).as_posix(), p.read_bytes()) for p in sorted(bundle.rglob("*")) if p.is_file()))
