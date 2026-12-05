"""Windows desktop application for reviewing, packing and installing Atlas firmware."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import os
from pathlib import Path
import re
import sys
import tkinter as tk
from tkinter import filedialog, ttk

from firmware import SourceMismatch
from package_files import default_folder, export_package, load_package
from project_build import validate_project
from usb_dialog import UsbUploadDialog


BOARDS = {"Flight computer": "flight", "Ground station": "ground"}
INPUTS = {"Package folder": "folder", "Compiled files": "build", "Package ZIP": "zip", "Complete Project": "project"}
SOURCE_TEXT = {
    "Match": "The embedded source fingerprint matches this project.",
    "Changed": "The embedded source fingerprint differs from this project.",
    "Unrecorded": "The image has no source fingerprint. Its source revision is unknown.",
    "NoCheckout": "Choose the project containing the firmware source to compare revisions.",
}
APP_DIR = (Path(sys.executable).resolve().parent if getattr(sys, "frozen", False)
           else Path(__file__).resolve().parents[1])


def is_complete_project(folder):
    try:
        validate_project(folder)
    except ValueError:
        return False
    return True


def nearby_project(location):
    for candidate in (location, *location.parents):
        if (is_complete_project(candidate)
                or (candidate / "output/Atlas-Startup-Kit.zip").is_file()
                or any((default_folder(candidate, role, "folder") / "manifest.json").is_file()
                       for role in BOARDS.values())):
            return candidate
    return location


class PackageManager:
    def __init__(self, window, project=None):
        self.window = window
        self.project = nearby_project(APP_DIR) if project is None else project
        self.package = None
        self.saved = None
        self.busy = False
        self.closing = False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.locations = {}
        self.programmer = None
        self.usb_dialog = None
        self.board = tk.StringVar(window, "Flight computer")
        self.input_kind = tk.StringVar(window, "Package folder")
        self.project_text = tk.StringVar(window, str(self.project))
        self.path = tk.StringVar(window)
        self.title = tk.StringVar(window, "Package review")
        self.summary = tk.StringVar(window)
        self.digest = tk.StringVar(window)
        self.expected = tk.StringVar(window)
        self.strict = tk.BooleanVar(window)
        self.feedback = tk.StringVar(window)
        self.locked_widgets = []
        self.layout()
        self.expected.trace_add("write", self.rules_changed)
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.after_idle(self.project_default)

    def layout(self):
        w = self.window
        w.title("Atlas Package Manager")
        icon = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent)) / "atlas-package.ico"
        if os.name == "nt" and icon.is_file():
            w.iconbitmap(default=str(icon))
        w.minsize(580, 450)
        menu = tk.Menu(w)
        self.file_menu = tk.Menu(menu, tearoff=False)
        self.file_menu.add_command(label="Open package ZIP…", accelerator="Ctrl+O", command=self.open_zip)
        self.file_menu.add_command(label="Save ZIP…", accelerator="Ctrl+S", command=lambda: self.save("zip"))
        self.file_menu.add_command(label="Save folder…", command=lambda: self.save("folder"))
        self.file_menu.add_command(label="Upload over USB-C…", accelerator="Ctrl+U", command=self.open_upload)
        self.file_menu.add_separator()
        self.file_menu.add_command(label="Close", command=self.close)
        menu.add_cascade(label="File", underline=0, menu=self.file_menu)
        w.configure(menu=menu)
        w.bind("<Control-o>", lambda event: self.open_zip())
        w.bind("<Control-s>", lambda event: self.save("zip"))
        w.bind("<Control-u>", lambda event: self.open_upload())
        style = ttk.Style(w)
        style.theme_use("clam")
        ink, muted, teal, paper = "#183344", "#495e69", "#006d73", "#f3f6f6"
        style.configure(".", font=("Segoe UI", 10), foreground=ink)
        style.configure("TFrame", background=paper)
        style.configure("TLabel", background=paper)
        style.configure("TCheckbutton", background=paper)
        style.configure("Heading.TLabel", font=("Segoe UI Semibold", 20), foreground=ink)
        style.configure("Section.TLabel", font=("Segoe UI Semibold", 14), foreground=ink)
        style.configure("Note.TLabel", foreground=muted)
        style.configure("TButton", padding=(10, 5))
        style.configure("Accent.TButton", background=teal, foreground="white")
        style.map("Accent.TButton", background=[("disabled", "#d4dcde"), ("active", "#00595e")],
                  foreground=[("disabled", "#53636a"), ("!disabled", "white")])
        style.configure("Treeview", rowheight=26)
        w.columnconfigure(0, weight=1)
        w.rowconfigure(0, weight=1)
        main = ttk.Frame(w, padding=(20, 14, 20, 12))
        main.grid(sticky="nsew")
        main.columnconfigure(0, weight=1)
        main.rowconfigure(4, weight=1)

        header = ttk.Frame(main)
        header.grid(row=0, column=0, sticky="ew", pady=(0, 12))
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="Atlas Package Manager", style="Heading.TLabel").grid(sticky="w")
        ttk.Button(header, text="Open manual", command=self.open_manual).grid(row=0, column=1)

        location = ttk.Frame(main)
        location.grid(row=1, column=0, sticky="ew")
        location.columnconfigure(1, weight=1)
        ttk.Label(location, text="Project folder").grid(row=0, column=0, sticky="w", padx=(0, 12))
        ttk.Entry(location, textvariable=self.project_text, state="readonly").grid(row=0, column=1, sticky="ew")
        self.button(location, "Change…", self.choose_project).grid(row=0, column=2, padx=(7, 0), sticky="ew")
        choices = ttk.Frame(location)
        choices.grid(row=1, column=0, columnspan=3, sticky="w", pady=8)
        ttk.Label(choices, text="Board").pack(side="left", padx=(0, 7))
        self.combo(choices, self.board, BOARDS, 16).pack(side="left")
        ttk.Label(choices, text="Input").pack(side="left", padx=(22, 7))
        self.combo(choices, self.input_kind, INPUTS, 16).pack(side="left")
        ttk.Label(location, text="Input path").grid(row=2, column=0, sticky="w")
        ttk.Entry(location, textvariable=self.path, state="readonly").grid(row=2, column=1, sticky="ew")
        self.button(location, "Browse…", self.browse).grid(row=2, column=2, padx=(7, 0), sticky="ew")
        ttk.Separator(main).grid(row=2, column=0, sticky="ew", pady=(14, 10))

        review = ttk.Frame(main)
        review.grid(row=3, column=0, sticky="ew")
        review.columnconfigure(0, weight=1)
        ttk.Label(review, textvariable=self.title, style="Section.TLabel").grid(row=0, column=0, sticky="w")
        self.review_button = self.button(review, "Review again", self.review)
        self.review_button.grid(row=0, column=1, sticky="e")
        self.summary_label = ttk.Label(review, textvariable=self.summary, style="Note.TLabel", wraplength=660)
        self.summary_label.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(3, 7))

        self.table = ttk.Treeview(main, columns=("name", "size"), show="headings", height=4, selectmode="browse")
        self.table.heading("name", text="Package file", anchor="w")
        self.table.heading("size", text="Bytes", anchor="e")
        self.table.column("name", width=380, minwidth=130)
        self.table.column("size", width=115, minwidth=75, anchor="e", stretch=False)
        self.table.grid(row=4, column=0, sticky="nsew")

        hashes = ttk.Frame(main)
        hashes.grid(row=5, column=0, sticky="ew", pady=(10, 0))
        hashes.columnconfigure(1, weight=1)
        for row, (label, var, state) in enumerate((
            ("HEX SHA-256", self.digest, "readonly"), ("Expected (optional)", self.expected, "normal")
        )):
            ttk.Label(hashes, text=label).grid(row=row, column=0, sticky="w", padx=(0, 9))
            entry = ttk.Entry(hashes, textvariable=var, state=state, font=("Consolas", 9), width=65)
            entry.grid(row=row, column=1, sticky="ew", pady=2)
            if state == "normal":
                self.locked_widgets.append((entry, "normal"))
        self.copy_button = ttk.Button(hashes, text="Copy", command=self.copy_hash)
        self.copy_button.grid(row=0, column=2, padx=(7, 0))
        strict = ttk.Checkbutton(main, text="Require a match to the current source before saving or uploading",
                                 variable=self.strict, command=self.rules_changed)
        strict.grid(row=6, column=0, sticky="w", pady=(7, 0))
        self.locked_widgets.append((strict, "normal"))

        actions = ttk.Frame(main)
        actions.grid(row=7, column=0, sticky="ew", pady=(10, 0))
        actions.columnconfigure(0, weight=1)
        self.open_button = ttk.Button(actions, text="Open saved folder", command=self.open_saved)
        self.open_button.grid(row=0, column=0, sticky="w")
        self.folder_button = ttk.Button(actions, text="Save folder…", command=lambda: self.save("folder"))
        self.folder_button.grid(row=0, column=1, padx=(8, 6))
        self.zip_button = ttk.Button(actions, text="Save ZIP…", command=lambda: self.save("zip"))
        self.zip_button.grid(row=0, column=2)
        self.upload_button = ttk.Button(actions, text="Upload over USB-C…", style="Accent.TButton", command=self.open_upload)
        self.upload_button.grid(row=0, column=3, padx=(8, 0))
        self.status = ttk.Label(main, textvariable=self.feedback, style="Note.TLabel", wraplength=660)
        self.status.grid(row=8, column=0, sticky="ew", pady=(7, 0))
        main.bind("<Configure>", lambda event: self.resize_notes(event.width))
        self.controls()

    def resize_notes(self, width):
        for label in (self.status, self.summary_label):
            label.configure(wraplength=max(250, width - 45))

    def button(self, parent, label, action):
        widget = ttk.Button(parent, text=label, command=action)
        self.locked_widgets.append((widget, "normal"))
        return widget

    def combo(self, parent, variable, options, width):
        widget = ttk.Combobox(parent, textvariable=variable, values=tuple(options), state="readonly", width=width)
        widget.bind("<<ComboboxSelected>>", lambda event: self.select_input())
        self.locked_widgets.append((widget, "readonly"))
        return widget

    def key(self):
        kind = INPUTS[self.input_kind.get()]
        return (None if kind == "zip" else BOARDS[self.board.get()], kind)

    def project_default(self):
        role = BOARDS[self.board.get()]
        self.input_kind.set("Package folder")
        if not (default_folder(self.project, role, "folder") / "manifest.json").is_file():
            if default_folder(self.project, role, "build").is_dir():
                self.input_kind.set("Compiled files")
            else:
                kit = self.project / "output/Atlas-Startup-Kit.zip"
                if kit.is_file():
                    self.input_kind.set("Package ZIP")
                    self.locations[(None, "zip")] = str(kit)
                elif is_complete_project(self.project):
                    self.input_kind.set("Complete Project")
        self.select_input()

    def select_input(self):
        role, kind = self.key()
        self.review_button.configure(text="Build & review" if kind == "project" else "Review again")
        if kind == "project":
            self.path.set(str(self.project))
            self.clear_review()
            if is_complete_project(self.project):
                self.title.set("Ready to build")
                self.summary.set(f"Select Build & review to build the {self.board.get().lower()} package.")
            else:
                self.title.set("Choose a complete project")
                self.summary.set("Use Browse to select the Atlas source repository folder.")
            return
        default = "" if kind == "zip" else str(default_folder(self.project, role, kind))
        self.path.set(self.locations.get(self.key(), default))
        self.review()

    def choose_project(self):
        picked = filedialog.askdirectory(parent=self.window, title="Choose the Atlas project folder",
                                         initialdir=self.project, mustexist=True)
        if picked:
            self.project = Path(picked)
            self.project_text.set(str(self.project))
            self.locations.clear()
            if self.key()[1] == "project":
                self.select_input()
            else:
                self.project_default()

    def browse(self):
        if self.key()[1] == "project":
            self.choose_project()
            return
        if self.key()[1] == "zip":
            self.open_zip()
            return
        current = Path(self.path.get())
        title = "Choose package folder" if self.key()[1] == "folder" else "Choose compiled files folder"
        picked = filedialog.askdirectory(parent=self.window, title=title, mustexist=True,
                                         initialdir=current if current.is_dir() else self.project)
        if picked:
            self.locations[self.key()] = picked
            self.select_input()

    def open_zip(self):
        if self.busy:
            return
        previous = self.locations.get((None, "zip"))
        picked = filedialog.askopenfilename(parent=self.window, title="Open package ZIP",
                                            initialdir=Path(previous).parent if previous else self.project,
                                            filetypes=[("ZIP archives", "*.zip")])
        if picked:
            self.input_kind.set("Package ZIP")
            self.locations[self.key()] = picked
            self.select_input()

    def rule_issue(self):
        if self.package is None:
            return ""
        pin = self.expected.get().strip()
        if pin and not re.fullmatch("[0-9a-fA-F]{64}", pin):
            return "Enter the full 64-character expected HEX digest."
        if pin and self.digest.get().lower() != pin.lower():
            return "The expected HEX digest differs from the reviewed file."
        if self.strict.get() and self.package.report["SourceStatus"] != "Match":
            return "A source match is required. Check the project folder and reviewed release."
        return ""

    def controls(self):
        for widget, enabled_state in self.locked_widgets:
            widget.configure(state="disabled" if self.busy else enabled_state)
        ready = self.package is not None and not self.busy and not self.rule_issue()
        for button in (self.folder_button, self.zip_button, self.upload_button):
            button.configure(state="normal" if ready else "disabled")
        for label in ("Save ZIP…", "Save folder…", "Upload over USB-C…"):
            self.file_menu.entryconfigure(label, state="normal" if ready else "disabled")
        self.file_menu.entryconfigure("Open package ZIP…", state="disabled" if self.busy else "normal")
        self.copy_button.configure(state="normal" if self.package is not None and not self.busy else "disabled")
        self.open_button.configure(state="normal" if self.saved is not None and not self.busy else "disabled")

    def rules_changed(self, *_):
        self.controls()
        if self.package is not None:
            match = "Expected digest matches." if self.expected.get().strip() else ""
            self.feedback.set(self.rule_issue() or match)

    def run(self, job, success, failure, progress=None):
        self.busy = True
        self.controls()
        future = self.pool.submit(job)

        def finish():
            done = future.done()
            if progress:
                progress()
            if not done:
                self.window.after(45, finish)
                return
            self.busy = False
            try:
                value = future.result()
            except Exception as error:
                failure(error)
            else:
                success(value)
            self.controls()
            if self.closing:
                self.close()
        self.window.after(25, finish)

    def clear_review(self):
        self.package = self.saved = None
        self.digest.set("")
        self.table.delete(*self.table.get_children())
        self.feedback.set("")
        self.controls()

    def review(self):
        if self.busy:
            return
        self.clear_review()
        if not self.path.get():
            self.title.set("Choose a package ZIP")
            self.summary.set("Use Browse to open a board package or an Atlas startup kit.")
            return
        path = Path(self.path.get())
        role, kind = BOARDS[self.board.get()], INPUTS[self.input_kind.get()]
        if not path.exists():
            self.title.set("Input not found")
            self.summary.set("Choose another folder or ZIP with Browse, or change the project folder.")
            return
        if kind == "project":
            self.title.set("Building Complete Project…")
            self.summary.set(f"Compiling {self.board.get()} firmware from {path}…")
        else:
            self.title.set("Reviewing files…")
            self.summary.set("Checking the package and its source information.")
        self.run(lambda: load_package(self.project, role, kind, path), self.reviewed, self.review_failed)

    def review_failed(self, error):
        self.title.set("Review failed")
        self.summary.set(str(error))

    def source_summary(self, report):
        state = report["SourceStatus"]
        self.summary.set(f"{report['Target']}  ·  {state}  ·  {SOURCE_TEXT[state]}")

    def reviewed(self, package):
        self.package = package
        report = package.report
        self.title.set(f"{self.board.get()} package verified")
        self.source_summary(report)
        for name, data in package.files.items():
            self.table.insert("", "end", values=(name, f"{len(data):,}"))
        self.digest.set(report["HexSha256"])
        self.rules_changed()

    def copy_hash(self):
        self.window.clipboard_clear()
        self.window.clipboard_append(self.digest.get())
        self.feedback.set(self.rule_issue() or "HEX digest copied.")

    def save(self, kind):
        if self.busy or self.package is None or self.rule_issue():
            return
        package = self.package
        initial = self.project / "output"
        options = dict(parent=self.window, initialdir=initial if initial.is_dir() else self.project)
        if kind == "zip":
            picked = filedialog.asksaveasfilename(title="Save reviewed package ZIP", initialfile=package.name + ".zip",
                                                  defaultextension=".zip", filetypes=[("ZIP archives", "*.zip")], **options)
        else:
            picked = filedialog.askdirectory(title="Choose where to create the package folder", mustexist=True, **options)
        if not picked:
            return
        dest = Path(picked)
        if kind == "zip" and self.key()[1] == "zip" and dest.resolve() == Path(self.path.get()).resolve():
            self.feedback.set("Choose a different ZIP name to preserve the opened archive.")
            return
        expected, strict = self.expected.get(), self.strict.get()
        self.saved = None
        self.feedback.set("Saving the reviewed package…")
        self.run(lambda: export_package(package, self.project, dest, kind, expected, strict),
                 self.exported, lambda error: self.operation_failed("Export", error))

    def operation_failed(self, action, error):
        if isinstance(error, SourceMismatch):
            self.package = replace(self.package, report=error.report)
            self.source_summary(error.report)
        self.feedback.set(f"{action} failed. {error}")

    def open_upload(self):
        if self.busy or self.package is None or self.rule_issue():
            return
        if self.usb_dialog and self.usb_dialog.window.winfo_exists():
            self.usb_dialog.window.lift()
            return
        self.usb_dialog = UsbUploadDialog(self)

    def exported(self, path):
        self.saved = path
        self.feedback.set(f"Saved to {path}")

    def open_path(self, path):
        try:
            os.startfile(path)
        except OSError as error:
            self.feedback.set(str(error))

    def open_saved(self):
        if self.saved is not None:
            self.open_path(self.saved if self.saved.is_dir() else self.saved.parent)

    def open_manual(self):
        manual = Path(getattr(sys, "_MEIPASS", APP_DIR / "output/pdf")) / "Firmware-Updates.pdf"
        self.open_path(manual)

    def close(self):
        if self.busy:
            self.closing = True
            self.feedback.set("Finishing the current operation before closing…")
            return
        if self.usb_dialog and self.usb_dialog.window.winfo_exists():
            self.usb_dialog.close()
        self.pool.shutdown(wait=False)
        self.window.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    PackageManager(window)
    window.mainloop()
