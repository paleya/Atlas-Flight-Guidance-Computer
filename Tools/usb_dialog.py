"""USB board selection, programmer progress and results for the desktop app."""
from pathlib import Path
from queue import Empty, SimpleQueue
import tkinter as tk
from tkinter import filedialog, ttk

import usb_upload
from windows_usb import connected_boards, product_name


class UsbUploadDialog:
    def __init__(self, manager):
        self.manager = manager
        self.package = manager.package
        self.role = self.package.report["Role"]
        self.window = w = tk.Toplevel(manager.window)
        w.title("Upload over USB-C")
        w.transient(manager.window)
        w.protocol("WM_DELETE_WINDOW", self.close)
        frame = ttk.Frame(w, padding=16)
        frame.pack(fill="both", expand=True)
        frame.columnconfigure(1, weight=1)
        frame.rowconfigure(5, weight=1)
        ttk.Label(frame, text=product_name(self.role), style="Section.TLabel").grid(
            row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(frame, text=self.package.report["Image"] + "   |   SHA-256 " + self.package.report["HexSha256"],
                  font=("Consolas", 9), wraplength=590).grid(row=1, column=0, columnspan=3, sticky="w", pady=(2, 12))

        self.programmer = manager.programmer or usb_upload.find_programmer()
        self.programmer_text = tk.StringVar(w, str(self.programmer or "Choose STM32_Programmer_CLI.exe"))
        ttk.Label(frame, text="Programmer").grid(row=2, column=0, sticky="w", padx=(0, 8))
        ttk.Entry(frame, textvariable=self.programmer_text, state="readonly").grid(row=2, column=1, sticky="ew")
        self.locate_button = ttk.Button(frame, text="Locate programmer…", command=self.locate)
        self.locate_button.grid(row=2, column=2, padx=(7, 0), sticky="ew")
        ttk.Label(frame, text="USB board").grid(row=3, column=0, sticky="w", padx=(0, 8))
        self.choice = ttk.Combobox(frame, state="readonly", width=48)
        self.choice.grid(row=3, column=1, sticky="ew", pady=6)
        self.choice.bind("<<ComboboxSelected>>", lambda event: self.controls())
        self.refresh_button = ttk.Button(frame, text="Refresh", command=self.refresh)
        self.refresh_button.grid(row=3, column=2, padx=(7, 0), sticky="ew")
        self.hint = tk.StringVar(w)
        ttk.Label(frame, textvariable=self.hint, style="Note.TLabel", wraplength=590).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(3, 10))

        output = ttk.Frame(frame)
        output.grid(row=5, column=0, columnspan=3, sticky="nsew")
        self.log = tk.Text(output, height=7, width=70, wrap="word", state="disabled", font=("Consolas", 9))
        scroll = ttk.Scrollbar(output, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.log.pack(fill="both", expand=True)
        actions = ttk.Frame(frame)
        actions.grid(row=6, column=0, columnspan=3, sticky="e", pady=(12, 0))
        self.close_button = ttk.Button(actions, text="Close", command=self.close)
        self.close_button.pack(side="left", padx=6)
        self.upload_button = ttk.Button(actions, text="Upload and verify", style="Accent.TButton", command=self.upload)
        self.upload_button.pack(side="left")
        self.devices = []
        self.preselect = True
        self.working = self.verified = False
        self.scan_error = ""
        self.events = SimpleQueue()
        self.timer = None
        self.poll()
        w.grab_set()

    def locate(self):
        picked = filedialog.askopenfilename(parent=self.window, title="Locate STM32CubeProgrammer",
                                            filetypes=[("STM32CubeProgrammer CLI", usb_upload.CLI_NAME)])
        if picked:
            self.manager.programmer = self.programmer = Path(picked)
            self.programmer_text.set(picked)
            self.controls()

    def selection(self):
        index = self.choice.current()
        return self.devices[index] if 0 <= index < len(self.devices) else None

    def refresh(self):
        if self.working or self.verified:
            return
        previous = self.selection()
        try:
            devices = connected_boards()
            self.scan_error = ""
        except OSError as error:
            devices, self.scan_error = [], str(error)
        if devices != self.devices:
            self.devices = devices
            self.choice.configure(values=[board.label for board in devices])
            self.choice.set("")
            if previous in devices:
                self.choice.current(devices.index(previous))
            elif self.preselect and len(devices) == 1:
                self.choice.current(0)
            if devices:
                self.preselect = False
        self.controls()

    def poll(self):
        self.refresh()
        self.timer = self.window.after(1500, self.poll)

    def controls(self):
        board = self.selection()
        ready = False
        if self.working:
            hint = "Upload in progress. Keep the board powered and USB connected."
        elif self.verified:
            hint = self.manager.feedback.get()
        elif not self.programmer:
            hint = "Install STM32CubeProgrammer with its USB DFU driver. Use Locate programmer for a custom installation."
        elif self.scan_error:
            hint = self.scan_error
        elif not self.devices:
            hint = "Connect a powered Atlas board with a USB-C data cable. The list updates automatically."
        elif not board:
            hint = "Choose the board by its USB serial number."
        elif board.role and board.role != self.role:
            hint = f"This board runs {product_name(board.role)}. Select the matching package or another board."
        else:
            ready = True
            if board.role:
                hint = f"Upload replaces the firmware on {board.port}. Close any dashboard or terminal using this port."
            else:
                hint = f"The bootloader reports only its serial. Confirm the physical board is the {product_name(self.role)} before uploading."
        self.hint.set(hint)
        editable = not self.working and not self.verified
        for widget in (self.locate_button, self.refresh_button):
            widget.configure(state="normal" if editable else "disabled")
        self.choice.configure(state="readonly" if editable else "disabled")
        self.close_button.configure(state="disabled" if self.working else "normal")
        self.upload_button.configure(state="normal" if ready else "disabled")

    def append(self, message):
        self.log.configure(state="normal")
        self.log.insert("end", message + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def drain(self):
        while True:
            try:
                self.append(self.events.get_nowait())
            except Empty:
                return

    def upload(self):
        if self.upload_button.instate(("disabled",)) or self.manager.busy or self.manager.rule_issue():
            return
        board = self.selection()
        expected, strict = self.manager.expected.get(), self.manager.strict.get()
        root, programmer = self.manager.project, self.programmer
        self.working = True
        self.controls()
        self.append(f"Checking {self.package.report['Image']} for {board.label}.")
        self.manager.run(lambda: usb_upload.upload_package(self.package, root, board, programmer,
                                                          expected, strict, self.events.put),
                         self.succeeded, self.failed, self.drain)

    def succeeded(self, serial):
        self.working, self.verified = False, True
        message = (f"Write verified for {product_name(self.role)}, DFU serial {serial}. "
                   "Return BOOT0 low if it was raised, then cycle the board’s main power with USB connected.")
        self.manager.feedback.set(message)
        self.append(message)
        self.controls()

    def failed(self, error):
        self.working = False
        self.manager.operation_failed("Upload", error)
        self.append(self.manager.feedback.get())
        if self.manager.rule_issue():
            self.close()
        else:
            self.refresh()

    def close(self):
        if not self.working:
            self.window.after_cancel(self.timer)
            self.window.destroy()
