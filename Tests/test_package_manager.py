"""Exercise package snapshots, exports and USB uploads with inert images."""
from contextlib import ExitStack
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch
import warnings
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Tools"))
import package_files as files
import project_build
import usb_upload as usb
import windows_usb
from windows_usb import UsbBoard
from test_firmware import fixture, fw


class UsbBench:
    """Simulate Windows plug events and CubeProgrammer at the process boundary."""
    def __init__(self, root, role):
        self.cli = root / "test programmer" / usb.CLI_NAME
        self.cli.parent.mkdir(exist_ok=True)
        self.cli.touch()
        self.cdc = UsbBoard("111111111111", "HUB#USB(2)", "COM14", role)
        self.dfu = UsbBoard("222222222222", self.cdc.location)
        self.other = UsbBoard("333333333333", "HUB#USB(1)")
        self.attached = [self.other, self.cdc]
        self.after_reset = [self.other, self.dfu]
        self.listing = (f"  Device Index           : USB1\n  Serial number          : {self.other.serial}\n"
                        f"  Device Index           : USB2\n  Serial number          : {self.dfu.serial}\n")
        self.identity = f"SN          : {self.dfu.serial}\nDevice ID   : 0x450\n"
        self.verification = "Download verified successfully"
        self.help = "USB port optional parameters:\n [sn=<serialNumber>] : Serial number of the usb dfu\nUART port optional parameters:"
        self.requests = []
        self.writes = []
        self.connections = []
        self.write_error = None
        self.write_exit = 0
        self.on_connect = None

    def simulate(self, args, **options):
        if args[1] == "--help":
            output = self.help
        elif args[1] == "-NoLogo":
            env = options["env"]
            self.requests.append((env["ATLAS_UPLOAD_COM"], env["ATLAS_UPLOAD_FRAME"]))
            self.attached = self.after_reset
            output = ""
        elif args[1:] == ["-l", "usb"]:
            output = self.listing
        elif args[1] == "-c":
            self.connections.append(args[1:])
            output = self.identity
            if "-w" in args:
                path = Path(args[args.index("-w") + 1])
                self.writes.append((path, path.read_bytes()))
                if self.write_error:
                    raise self.write_error
                output += self.verification
            elif self.on_connect:
                self.on_connect()
        else:
            raise AssertionError(f"Unexpected invocation {args}")
        code = self.write_exit if "-w" in args else 0
        return subprocess.CompletedProcess(args, code, output.replace("\n", "\r\n").encode())

    def simulate_hardware(self):
        stack = ExitStack()
        stack.enter_context(patch.object(usb, "connected_boards", side_effect=lambda: list(self.attached)))
        stack.enter_context(patch.object(subprocess, "run", side_effect=self.simulate))
        stack.enter_context(patch.object(usb, "DFU_WAIT_SECONDS", 0))
        stack.enter_context(patch.dict(os.environ, {"SystemRoot": "C:/Windows"}))
        return stack


class BuildDiagnostics(unittest.TestCase):
    def test_verbose_progress_keeps_the_first_compiler_error(self):
        stdout = "\n".join(f"[{index}%] Compiling example.c" for index in range(100))
        stderr = "example.c:7: error: missing declaration\n    example();\n    ^~~~~~~"
        result = subprocess.CompletedProcess([], 2, stdout, stderr)
        self.assertEqual(project_build._failure_excerpt(result), stderr)

    def test_configure_and_windows_build_diagnostics_on_stdout(self):
        for error in ("CMake Error at CMakeLists.txt:4 (message):\n  Missing example input",
                      "example.c(7): fatal error C1083: Cannot open input file"):
            with self.subTest(error=error):
                result = subprocess.CompletedProcess([], 1, f"Preparing\n{error}\n", "Build stopped")
                self.assertEqual(project_build._failure_excerpt(result), error)

    def test_long_paths_and_empty_output(self):
        long_error = "a" * 4000 + ": error: missing input " + "x" * 4000
        result = subprocess.CompletedProcess([], 1, "", long_error)
        summary = project_build._failure_excerpt(result)
        self.assertIn("error: missing input", summary)
        self.assertLessEqual(len(summary), 240)
        result = subprocess.CompletedProcess([], 7, "", "")
        self.assertIn("code 7", project_build._failure_excerpt(result))


class DesktopPackages(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory(prefix="atlas package test ")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        (self.root / "Core").mkdir()
        (self.root / "CMakeLists.txt").write_text("project(fixture)\n")
        (self.root / "Core/application.cmake").write_text("# fixture\n")
        stamp = fw.SOURCE_MARK + fw.source_fingerprint(self.root).encode() + b"\0"
        for role in fw.STEMS:
            raw = files.default_folder(self.root, role, "build")
            raw.mkdir(parents=True)
            fixture(raw, role, extra=stamp)
            fw.package(role, raw, files.default_folder(self.root, role, "folder"))

    def load(self, role, kind="folder"):
        return files.load_package(self.root, role, kind, files.default_folder(self.root, role, kind))

    def test_pack_build_outputs_both_roles_and_reopen_exact_snapshot(self):
        for role in fw.STEMS:
            with self.subTest(role=role):
                package = self.load(role, "build")
                self.assertEqual(package.report["SourceStatus"], "Match")
                image = package.report["Image"]
                (files.default_folder(self.root, role, "build") / image).write_bytes(b"later build")
                pin = package.report["HexSha256"].upper()
                archive = files.export_package(package, self.root, self.root / f"{role}.zip", "zip", pin, True)
                folder = files.export_package(package, self.root, self.root, "folder", pin, True)
                next_folder = files.export_package(package, self.root, self.root, "folder")
                self.assertNotEqual(folder, next_folder)
                self.assertIn(role, folder.name)
                for kind, path in (("folder", folder), ("zip", archive), ("folder", next_folder)):
                    copy = files.load_package(self.root, role, kind, path)
                    self.assertEqual(copy.files, package.files)
                with self.assertRaises(ValueError):
                    files.load_package(self.root, "ground" if role == "flight" else "flight", "folder", folder)

    def test_old_and_changed_sources_pinned_digest_and_failed_write(self):
        package = self.load("flight")
        destination = self.root / "preserved.zip"
        destination.write_bytes(b"previous archive")
        (self.root / "Core/added.h").write_text("/* edit after review */\n")
        with self.assertRaisesRegex(ValueError, "Changed"):
            files.export_package(package, self.root, destination, "zip", require_current=True)
        with self.assertRaisesRegex(ValueError, "reviewed image"):
            files.export_package(package, self.root, destination, "zip", expected_hex="0" * 64)
        self.assertEqual(destination.read_bytes(), b"previous archive")
        parent = self.root / "exports"
        parent.mkdir()
        with patch.object(Path, "write_bytes", side_effect=OSError("simulated storage failure")):
            with self.assertRaisesRegex(OSError, "storage"):
                files.export_package(package, self.root, parent, "folder")
        self.assertEqual(list(parent.iterdir()), [])
        raw = files.default_folder(self.root, "flight", "build")
        fixture(raw, "flight")
        self.assertEqual(self.load("flight", "build").report["SourceStatus"], "Unrecorded")

    def test_existing_manifest_is_checked_even_in_compiled_files_mode(self):
        folder = files.default_folder(self.root, "ground", "folder")
        (folder / "atlas-ground.hex").write_text("damaged")
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            files.load_package(self.root, "ground", "build", folder)
        (folder / "manifest.json").unlink()
        with self.assertRaisesRegex(ValueError, "manifest.json"):
            files.load_package(self.root, "ground", "folder", folder)

    def test_kit_reads_only_selected_members_and_rejects_ambiguity(self):
        archive = self.root / "kit.zip"
        packages = {role: self.load(role) for role in fw.STEMS}
        with zipfile.ZipFile(archive, "w") as output:
            for role, package in packages.items():
                for name, data in package.files.items():
                    output.writestr(f"build/deploy/{role}/{name}", data)
            output.writestr("../escaped.txt", b"ignore")
        for role, package in packages.items():
            self.assertEqual(files.load_package(self.root, role, "zip", archive).files, package.files)
        unpacked = self.root / "unpacked"
        unpacked.mkdir()
        files.read_archive(archive, "flight", unpacked)
        self.assertEqual({p.name for p in unpacked.iterdir()}, set(packages["flight"].files))
        self.assertFalse((self.root / "escaped.txt").exists())
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            with zipfile.ZipFile(archive, "a") as output:
                output.writestr("build/deploy/ground/atlas-ground.hex", b"duplicate")
        with self.assertRaisesRegex(ValueError, "one copy"):
            files.load_package(self.root, "ground", "zip", archive)
        with zipfile.ZipFile(archive, "a") as output:
            output.writestr("manifest.json", packages["flight"].files["manifest.json"])
        with self.assertRaisesRegex(ValueError, "one package"):
            files.load_package(self.root, "flight", "zip", archive)

    def test_usb_cdc_both_roles_write_the_snapshot_to_the_new_dfu_serial(self):
        for role, frame in (("flight", "@U1,DFU,FLIGHT*A4D9"), ("ground", "@U1,DFU,GROUND*9886")):
            with self.subTest(role=role):
                bench = UsbBench(self.root, role)
                if role == "flight":
                    package = self.load(role, "build")
                    source = files.default_folder(self.root, role, "build") / package.report["Image"]
                else:
                    source = files.export_package(self.load(role), self.root, self.root / "input.zip", "zip")
                    package = files.load_package(self.root, role, "zip", source)
                image = package.report["Image"]
                source.write_bytes(b"later build")
                log = []
                with bench.simulate_hardware():
                    serial = usb.upload_package(package, self.root, bench.cdc, bench.cli,
                                                package.report["HexSha256"].upper(), True, log.append)
                self.assertEqual(serial, bench.dfu.serial)
                self.assertEqual(bench.requests, [("COM14", frame)])
                (staged, data), = bench.writes
                self.assertEqual(data, package.files[image])
                self.assertFalse(staged.exists())
                connect = ["-c", "port=USB2", "sn=" + serial]
                self.assertEqual(bench.connections, [connect, [*connect, "-w", str(staged), "-v"]])
                self.assertIn("Download verified successfully", "\n".join(log))

    def test_usb_direct_dfu_and_programmer_failures(self):
        package = self.load("ground")
        bench = UsbBench(self.root, "ground")
        bench.attached = bench.after_reset
        def upload():
            return usb.upload_package(package, self.root, bench.dfu, bench.cli, "", False, lambda msg: None)
        with bench.simulate_hardware():
            self.assertEqual(upload(), bench.dfu.serial)
            self.assertFalse(bench.requests)
            bench.verification = "File download complete"
            with self.assertRaisesRegex(RuntimeError, "Upload unverified"):
                upload()
            bench.write_error = subprocess.TimeoutExpired(["programmer"], 240)
            with self.assertRaisesRegex(RuntimeError, "installed image is unknown.*timed out"):
                upload()
            bench.write_error = None
            bench.verification, bench.write_exit = "Error: USB disconnected", 1
            with self.assertRaisesRegex(RuntimeError, "installed image is unknown.*exited with code 1"):
                upload()
            self.assertEqual(len(bench.writes), 4)
            self.assertFalse(any(p.exists() for p, _ in bench.writes))
            bench.identity = "SN : AAAAAA\nDevice ID : 0x450\n"
            with self.assertRaisesRegex(ValueError, "serial"):
                upload()
            bench.identity = f"SN : {bench.dfu.serial}\nDevice ID : 0x413\n"
            with self.assertRaisesRegex(ValueError, "family"):
                upload()
            self.assertEqual(len(bench.writes), 4)

    def test_usb_handoff_never_guesses_a_new_device_or_an_index(self):
        package = self.load("flight")
        bench = UsbBench(self.root, "flight")
        def upload():
            return usb.upload_package(package, self.root, bench.cdc, bench.cli, "", False, lambda msg: None)
        with bench.simulate_hardware():
            for available in ([bench.other], [UsbBoard("444444444444", "HUB#USB(4)")],
                              [UsbBoard(bench.other.serial, bench.cdc.location)]):
                bench.attached = [bench.cdc, bench.other]
                bench.after_reset = available
                with self.assertRaisesRegex(RuntimeError, "identify the selected board"):
                    upload()
            bench.attached = [bench.cdc]
            bench.after_reset = [bench.dfu]
            bench.listing = bench.listing.replace(bench.other.serial, bench.dfu.serial)
            with self.assertRaisesRegex(ValueError, "same serial"):
                upload()
            self.assertFalse(bench.writes)
            self.assertFalse(bench.connections)
        self.assertIsNone(usb._programmer_port("No STM32 device in DFU mode connected", bench.dfu.serial))
        self.assertTrue(usb._same_socket_or_serial(UsbBoard(bench.dfu.serial, "", "COM5", "flight"), bench.dfu))
        self.assertFalse(usb._same_socket_or_serial(UsbBoard(bench.cdc.serial, "", "COM5", "flight"), bench.dfu))

    def test_usb_checks_rules_programmer_and_selection_before_reset(self):
        package = self.load("flight")
        bench = UsbBench(self.root, "flight")
        def upload(board=None, programmer=None, pin="", strict=False):
            return usb.upload_package(package, self.root, board or bench.cdc, programmer or bench.cli,
                                      pin, strict, lambda msg: None)
        with bench.simulate_hardware():
            with self.assertRaisesRegex(ValueError, "role"):
                upload(UsbBoard(bench.cdc.serial, bench.cdc.location, bench.cdc.port, "ground"))
            with self.assertRaisesRegex(ValueError, "HEX SHA-256"):
                upload(pin="0" * 64)
            with self.assertRaisesRegex(ValueError, "disconnected"):
                upload(UsbBoard("REPLACEMENT", bench.cdc.location, bench.cdc.port, "flight"))
            with self.assertRaisesRegex(ValueError, "Install STM32CubeProgrammer"):
                upload(programmer=self.root / "missing.exe")
            with patch.object(bench, "help", "USB port optional parameters:\n [PID=...]\nUART port optional parameters:\n [sn=]"):
                with self.assertRaisesRegex(ValueError, "serial selection"):
                    upload()
            self.assertFalse(bench.requests)
            bench.on_connect = lambda: (self.root / "Core/application.cmake").write_text("# changed")
            with self.assertRaisesRegex(usb.firmware.SourceMismatch, "Changed"):
                upload(strict=True)
            self.assertEqual(len(bench.requests), 1)
            with self.assertRaisesRegex(usb.firmware.SourceMismatch, "Changed"):
                upload(strict=True)
            self.assertEqual(len(bench.requests), 1)
            self.assertFalse(bench.writes)

    @unittest.skipUnless(os.name == "nt", "Windows USB Plug and Play")
    def test_windows_recognizes_roles_and_the_physical_composite_parent(self):
        flight = r"USB\VID_0483&PID_5740\111111111111"
        ground = r"USB\VID_0483&PID_5740\222222222222"
        child = r"USB\VID_0483&PID_5740&MI_00\6&915C304&0&0000"
        unknown = r"USB\VID_0483&PID_5740\333333333333"
        dfu = r"USB\VID_0483&PID_DF11\444444444444"
        product = {ground: "Atlas Ground Station", flight: "Atlas Flight Computer", unknown: "STM32 Virtual ComPort"}
        def prop(api, instance, key):
            if key is windows_usb._PARENT:
                return ground if instance == child else ""
            if key is windows_usb._LOCATION:
                return {ground: "USB(1)", flight: "USB(2)", dfu: "USB(3)"}.get(instance, "")
            return product.get(instance, "")
        ports = {child: "COM12", flight: "COM4"}
        with patch.object(windows_usb, "_usb_ids", return_value=[flight, ground, child, unknown, dfu]), \
             patch.object(windows_usb, "_property", side_effect=prop), \
             patch.object(windows_usb, "_com_port", side_effect=lambda instance: ports.get(instance, "")):
            self.assertEqual(windows_usb.connected_boards(), [UsbBoard("111111111111", "USB(2)", "COM4", "flight"),
                             UsbBoard("222222222222", "USB(1)", "COM12", "ground"), UsbBoard("444444444444", "USB(3)")])


    def test_complete_project_builds_both_roles_at_arbitrary_path_and_uploads(self):
        project = self.root / "moved checkout with spaces"
        (project / "Core").mkdir(parents=True)
        (project / "CMakeLists.txt").write_text("project(atlas_fixture)\n")
        (project / "Core/application.cmake").write_text("# fixture\n")
        (project / "Core/arm.cmake").write_text("# arm\n")
        stale_cache = project / "build/package-manager/recorder/CMakeCache.txt"
        stale_cache.parent.mkdir(parents=True)
        stale_cache.write_text("CMAKE_HOME_DIRECTORY:INTERNAL=/old/path\nCMAKE_GENERATOR:INTERNAL=Ninja\nATLAS_ROLE:STRING=recorder\n")

        invocations = []
        fake_tools = {
            "cmake": "cmake",
            "generator": "Ninja",
            "make_program": "ninja",
            "arm_gcc": "arm-none-eabi-gcc",
            "python": sys.executable,
            "env": dict(os.environ),
        }

        def fake_cmake(args, **kwargs):
            invocations.append((args, kwargs.get("cwd")))
            if "-S" in args:
                bdir = Path(args[args.index("-B") + 1])
                if bdir.name == "recorder":
                    self.assertNotIn("/old/path", stale_cache.read_text() if stale_cache.exists() else "")
                bdir.mkdir(parents=True, exist_ok=True)
                role_arg = next(a for a in args if a.startswith("-DATLAS_ROLE=")).split("=", 1)[1]
                (bdir / "CMakeCache.txt").write_text(
                    f"CMAKE_HOME_DIRECTORY:INTERNAL={project}\nCMAKE_GENERATOR:INTERNAL=Ninja\nATLAS_ROLE:STRING={role_arg}\n"
                )
            elif "--build" in args:
                self.assertIn("--clean-first", args)
                bdir = Path(args[args.index("--build") + 1])
                atlas_role = "recorder" if bdir.name == "recorder" else "ground"
                pkg_role = "flight" if atlas_role == "recorder" else "ground"
                stamp = fw.SOURCE_MARK + fw.source_fingerprint(project).encode() + b"\0"
                fixture(bdir, pkg_role, extra=stamp)
            return subprocess.CompletedProcess(args, 0, "", "")

        with patch.object(project_build, "find_toolchain", return_value=fake_tools),              patch.object(project_build.subprocess, "run", side_effect=fake_cmake):
            for role, expected_atlas_role in (("flight", "recorder"), ("ground", "ground")):
                with self.subTest(role=role):
                    package = files.load_package(project, role, "project", project)
                    self.assertEqual(package.report["SourceStatus"], "Match")
                    self.assertEqual(package.report["Role"], role)
                    cfg_args, cfg_cwd = invocations[-2]
                    self.assertEqual(Path(cfg_cwd), project)
                    self.assertIn(f"-DATLAS_ROLE={expected_atlas_role}", cfg_args)
                    bench = UsbBench(self.root, role)
                    with bench.simulate_hardware():
                        serial = usb.upload_package(package, project, bench.cdc, bench.cli,
                                                    package.report["HexSha256"].upper(), True, lambda _: None)
                    self.assertEqual(serial, bench.dfu.serial)
                    (_, written), = bench.writes
                    self.assertEqual(written, package.files[package.report["Image"]])

        # Build failure reports cleanly and non-project folders are rejected.
        with self.assertRaisesRegex(ValueError, "CMakeLists.txt"):
            files.load_package(self.root, "flight", "project", self.root / "empty")
        with patch.object(project_build, "find_toolchain", return_value=fake_tools),              patch.object(project_build.subprocess, "run",
                          return_value=subprocess.CompletedProcess(["cmake"], 1, "", "compiler error")):
            with self.assertRaisesRegex(RuntimeError, "compiler error"):
                files.load_package(project, "flight", "project", project)

    def open_window(self, project):
        try:
            import tkinter as tk
            import package_manager as desktop
        except ImportError as error:
            self.skipTest(str(error))
        try:
            window = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        window.withdraw()
        app = desktop.PackageManager(window, project)
        self.addCleanup(app.close)

        def settle():
            deadline = time.monotonic() + 15
            window.update()
            while app.busy and time.monotonic() < deadline:
                time.sleep(.01)
                window.update()
            self.assertFalse(app.busy)

        def select(variable, text):
            combo = next(widget for widget, _ in app.locked_widgets
                         if widget.winfo_class() == "TCombobox"
                         and str(widget.cget("textvariable")) == str(variable))
            combo.set(text)
            combo.event_generate("<<ComboboxSelected>>")
            settle()

        return desktop, app, settle, select

    def test_nearby_project_finds_the_closest_checkout_or_startup_kit(self):
        try:
            from package_manager import nearby_project
        except ImportError as error:
            self.skipTest(str(error))
        checkout = self.root / "checkout"
        (checkout / "Core").mkdir(parents=True)
        for marker in ("CMakeLists.txt", "Core/application.cmake", "Core/arm.cmake"):
            (checkout / marker).touch()
        kit = checkout / "build/usb-dfu/deploy"
        app = kit / "apps/extracted/Atlas-Package-Manager"
        (app / "build/deploy").mkdir(parents=True)
        self.assertEqual(nearby_project(app), checkout)

        manifest = files.default_folder(kit, "ground", "folder") / "manifest.json"
        manifest.parent.mkdir(parents=True)
        manifest.touch()
        self.assertEqual(nearby_project(app), kit)
        manifest.unlink()
        (kit / "output").mkdir()
        (kit / "output/Atlas-Startup-Kit.zip").touch()
        self.assertEqual(nearby_project(app), kit)

    def test_complete_project_waits_for_review_and_preserves_the_chosen_folder(self):
        checkout = self.root / "source checkout"
        (checkout / "Core").mkdir(parents=True)
        for marker in ("CMakeLists.txt", "Core/application.cmake", "Core/arm.cmake"):
            (checkout / marker).touch()
        desktop, app, settle, select = self.open_window(checkout)
        with patch.object(desktop, "load_package", return_value=self.load("ground")) as load:
            settle()
            self.assertEqual(app.input_kind.get(), "Complete Project")
            self.assertEqual(app.path.get(), str(checkout))
            load.assert_not_called()
            for choose, folder in ((app.choose_project, self.root), (app.browse, checkout)):
                with patch.object(desktop.filedialog, "askdirectory", return_value=str(folder)):
                    choose()
                self.assertEqual(app.input_kind.get(), "Complete Project")
                self.assertEqual(app.project_text.get(), str(folder))
                self.assertEqual(app.path.get(), str(folder))
            select(app.board, "Ground station")
            load.assert_not_called()
            app.review_button.invoke()
            settle()
            load.assert_called_once_with(checkout, "ground", "project", checkout)
            self.assertTrue(app.digest.get())
            self.assertTrue(app.zip_button.instate(("!disabled",)))

            app.saved = self.root / "previous export"
            select(app.board, "Flight computer")
            self.assertEqual(load.call_count, 1)
            self.assertIsNone(app.package)
            self.assertIsNone(app.saved)
            self.assertEqual(app.digest.get(), "")
            self.assertEqual(app.table.get_children(), ())
            for button in (app.zip_button, app.folder_button, app.upload_button, app.open_button):
                self.assertTrue(button.instate(("disabled",)))

            with patch.object(desktop.filedialog, "askdirectory", return_value=str(self.root)):
                app.choose_project()
            self.assertEqual(app.title.get(), "Choose a complete project")
            select(app.input_kind, "Package folder")
            self.assertEqual(load.call_count, 2)
            self.assertTrue(app.digest.get())
            select(app.input_kind, "Complete Project")
            self.assertEqual(load.call_count, 2)
            self.assertIsNone(app.package)
            self.assertEqual(app.digest.get(), "")

    def test_window_controls_export_reopen_reject_and_recover(self):
        desktop, app, settle, select = self.open_window(self.root)

        def enabled(button):
            return button.instate(("!disabled",))

        settle()
        self.assertEqual(app.package.report["Role"], "flight")
        self.assertTrue(enabled(app.upload_button))
        import usb_dialog
        bench = UsbBench(self.root, "flight")
        visible = []
        with bench.simulate_hardware(), patch.object(usb_dialog, "connected_boards", side_effect=lambda: list(visible)):
            app.programmer = bench.cli
            app.upload_button.invoke()
            dialog = app.usb_dialog
            self.assertFalse(enabled(dialog.upload_button))
            wrong = UsbBoard("444444444444", "USB(4)", "COM4", "ground")
            visible.append(wrong)
            dialog.refresh()
            self.assertFalse(enabled(dialog.upload_button))
            visible[:] = [bench.cdc, wrong]
            dialog.refresh()
            dialog.choice.current(0)
            dialog.controls()
            self.assertTrue(enabled(dialog.upload_button))
            self.assertFalse(bench.requests)
            dialog.upload_button.invoke()
            self.assertTrue(app.busy)
            self.assertFalse(enabled(dialog.upload_button))
            dialog.close()
            self.assertTrue(dialog.window.winfo_exists())
            settle()
            self.assertTrue(dialog.verified)
            self.assertIn(bench.dfu.serial, app.feedback.get())
            self.assertIn("Download verified successfully", dialog.log.get("1.0", "end"))
            dialog.close()
        select(app.board, "Ground station")
        select(app.input_kind, "Compiled files")
        self.assertEqual(len(app.table.get_children()), 4)
        self.assertTrue(enabled(app.zip_button))
        app.expected.set("0" * 64)
        self.assertFalse(enabled(app.zip_button))
        self.assertFalse(enabled(app.upload_button))
        app.expected.set(app.digest.get().upper())
        self.assertTrue(enabled(app.zip_button))
        archive = self.root / "saved package.zip"
        with patch.object(desktop.filedialog, "asksaveasfilename", return_value=""):
            app.zip_button.invoke()
        self.assertIsNone(app.saved)
        with patch.object(desktop.filedialog, "asksaveasfilename", return_value=str(archive)):
            app.zip_button.invoke()
            settle()
        self.assertEqual(app.saved, archive)
        select(app.input_kind, "Package ZIP")
        self.assertFalse(enabled(app.zip_button))
        with patch.object(desktop.filedialog, "askopenfilename", return_value=str(archive)):
            app.browse()
            settle()
        self.assertTrue(enabled(app.folder_button))
        with patch.object(desktop.filedialog, "askdirectory", return_value=str(self.root)):
            app.folder_button.invoke()
            settle()
        self.assertEqual(fw.verify(app.saved / "manifest.json", "ground")["role"], "ground")
        select(app.board, "Flight computer")
        self.assertIsNone(app.package)
        self.assertFalse(enabled(app.zip_button))
        self.assertEqual(app.digest.get(), "")
        self.assertEqual(app.table.get_children(), ())
        select(app.board, "Ground station")
        app.strict.set(True)
        app.rules_changed()
        (self.root / "Core/application.cmake").write_text("# edit after verification\n")
        with patch.object(desktop.filedialog, "asksaveasfilename", return_value=str(self.root / "stale.zip")):
            app.zip_button.invoke()
            settle()
        self.assertIn("Changed", app.feedback.get())
        self.assertFalse((self.root / "stale.zip").exists())
        self.assertFalse(enabled(app.zip_button))
        self.assertEqual(app.package.report["SourceStatus"], "Changed")
        app.review()
        settle()
        self.assertFalse(enabled(app.zip_button))
        self.assertEqual(app.package.report["SourceStatus"], "Changed")


if __name__ == "__main__":
    unittest.main()
