#!/usr/bin/env python3
"""
mavcyd MSC utility - browse / upload / download files on the CYD's microSD
card over UART (MSC mode on the GCS, 921600 baud).

Wiring (USB-UART adapter):
    adapter RX <- ESP32 GPIO1 (TX0)    adapter TX -> ESP32 GPIO0 (RX0)
    GND -> GND

Frame: 0xAA 0x55 | type u8 | len u16le | payload | xor-checksum
Host->dev: PING(01) LIST(02) GET(03) PUT(04) DEL(05) MKDIR(06)
Dev->host: PONG(81) DATA(82) FILE(83) READY(84) OK(8F) ERR(8E)

Requires:  pip install pyserial
"""
import os
import struct
import sys
import threading
import queue
import time

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")

SOF = b"\xAA\x55"
T_PING, T_LIST, T_GET, T_PUT, T_DEL, T_MKDIR = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
T_PONG, T_DATA, T_FILE, T_READY, T_OK, T_ERR = 0x81, 0x82, 0x83, 0x84, 0x8F, 0x8E
BAUD = 921600


def frame(ftype, payload=b""):
    n = len(payload)
    cs = ftype ^ (n & 0xFF) ^ ((n >> 8) & 0xFF)
    for b in payload:
        cs ^= b
    return SOF + bytes([ftype, n & 0xFF, n >> 8]) + payload + bytes([cs])


class Link(threading.Thread):
    """Background reader: decodes frames from the CYD into self.events."""

    def __init__(self, port, baud=BAUD):
        super().__init__(daemon=True)
        # Open WITHOUT pulsing the reset lines: programmer-style adapters
        # (DTR/RTS wired to EN/GPIO0) reboot the ESP32 on a default open.
        # The states must be set BEFORE open() to apply at open time.
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.open()
        self.events = queue.Queue()
        self.rx = bytearray()
        self.alive = True

    def run(self):
        while self.alive:
            try:
                data = self.ser.read(4096)
            except Exception:
                self.alive = False
                break
            if data:
                self._feed(data)

    def _feed(self, data):
        self.rx.extend(data)
        while True:
            i = self.rx.find(SOF)
            if i < 0:
                if len(self.rx) > 1:
                    del self.rx[:-1]        # keep a possible split 0xAA
                return
            if i:
                del self.rx[:i]
            if len(self.rx) < 5:
                return
            ftype = self.rx[2]
            ln = self.rx[3] | (self.rx[4] << 8)
            if ln > 600:
                del self.rx[:2]
                continue
            if len(self.rx) < 5 + ln + 1:
                return
            pl = bytes(self.rx[5:5 + ln])
            cs = self.rx[5 + ln]
            calc = ftype ^ (ln & 0xFF) ^ ((ln >> 8) & 0xFF)
            for b in pl:
                calc ^= b
            del self.rx[:6 + ln]
            if cs == calc:
                self.events.put((ftype, pl))

    def send(self, ftype, payload=b""):
        self.ser.write(frame(ftype, payload))

    def close(self):
        self.alive = False
        try:
            self.ser.close()
        except Exception:
            pass


def drain(link):
    while True:
        try:
            link.events.get_nowait()
        except queue.Empty:
            return


def request(link, ftype, payload=b"", stop=(T_OK,), timeout=6.0):
    """Send one command; collect frames until one of *stop* arrives.
    Returns (frames, stop_type, err_or_None)."""
    drain(link)
    link.send(ftype, payload)
    frames = []
    end = time.time() + timeout
    while time.time() < end:
        try:
            t, pl = link.events.get(timeout=0.2)
        except queue.Empty:
            continue
        if t == T_ERR:
            return frames, t, pl.decode(errors="replace")
        if t in stop:
            return frames, t, None
        frames.append((t, pl))
    return frames, 0, "timeout"


def op_ping(link):
    drain(link)
    link.send(T_PING)
    try:
        t, pl = link.events.get(timeout=2.0)
    except queue.Empty:
        return None
    return pl.decode(errors="replace") if t == T_PONG else None


def op_list(link, path):
    frames, _, err = request(link, T_LIST, path.encode())
    if err:
        raise RuntimeError(err)
    text = b"".join(pl for t, pl in frames if t == T_DATA).decode(errors="replace")
    entries = []
    for line in text.split(chr(10)):
        if not line:
            continue
        p = line.split(chr(9))
        if p[0] == "D" and len(p) >= 2:
            entries.append(("dir", p[1], 0))
        elif p[0] == "F" and len(p) >= 3:
            entries.append(("file", p[1], int(p[2])))
    return entries


def op_download(link, rpath, local, progress=None):
    frames, _, err = request(link, T_GET, rpath.encode(), timeout=60.0)
    if err:
        raise RuntimeError(err)
    size = None
    chunks = []
    for t, pl in frames:
        if t != T_FILE:
            continue
        if size is None and len(pl) == 4:
            size = int.from_bytes(pl, "little")
            continue
        chunks.append(pl)
        if progress:
            progress(sum(len(c) for c in chunks), size or 0)
    data = b"".join(chunks)
    if size is not None and len(data) != size:
        raise RuntimeError("size mismatch (%d != %d)" % (len(data), size))
    with open(local, "wb") as f:
        f.write(data)


def op_upload(link, local, rpath, progress=None):
    with open(local, "rb") as f:
        data = f.read()
    _, t, err = request(link, T_PUT, struct.pack("<I", len(data)) + rpath.encode(),
                        stop=(T_READY, T_OK), timeout=10.0)
    if err:
        raise RuntimeError(err)
    if t == T_OK:
        return                                   # empty file, already done
    off = 0
    while off < len(data):
        chunk = data[off:off + 512]
        _, t, err = request(link, T_FILE, chunk, stop=(T_READY, T_OK), timeout=15.0)
        if err:
            raise RuntimeError(err)
        off += len(chunk)
        if progress:
            progress(off, len(data))
    if t != T_OK:
        raise RuntimeError("device did not confirm the transfer")


def op_delete(link, rpath):
    _, _, err = request(link, T_DEL, rpath.encode())
    if err:
        raise RuntimeError(err)


def op_mkdir(link, rpath):
    _, _, err = request(link, T_MKDIR, rpath.encode())
    if err:
        raise RuntimeError(err)


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("mavcyd MSC - CYD microSD over UART")
        self.link = None
        self.path = "/"
        self.ui = queue.Queue()

        top = ttk.Frame(root, padding=4)
        top.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(top, text="Port:").pack(side=tk.LEFT)
        self.port = ttk.Combobox(top, width=22, state="readonly")
        self.port.pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="Rescan", command=self.scan_ports).pack(side=tk.LEFT)
        self.conn = ttk.Button(top, text="Connect", command=self.toggle_conn)
        self.conn.pack(side=tk.LEFT, padx=4)
        self.hint = ttk.Label(top, text="enable Settings > MSC mode on the GCS first")
        self.hint.pack(side=tk.LEFT, padx=8)

        nav = ttk.Frame(root, padding=4)
        nav.pack(side=tk.TOP, fill=tk.X)
        ttk.Button(nav, text="Up", width=4, command=self.go_up).pack(side=tk.LEFT)
        self.pathvar = tk.StringVar(value="/")
        ent = ttk.Entry(nav, textvariable=self.pathvar, width=30)
        ent.pack(side=tk.LEFT, padx=2)
        ent.bind("<Return>", lambda e: self.nav_to(self.pathvar.get()))
        ttk.Button(nav, text="Go", command=lambda: self.nav_to(self.pathvar.get())).pack(side=tk.LEFT)
        for label, cmd in (("Refresh", self.refresh), ("Upload", self.upload),
                           ("Download", self.download), ("Delete", self.delete),
                           ("New dir", self.mkdir)):
            ttk.Button(nav, text=label, command=cmd).pack(side=tk.LEFT, padx=2)

        self.tree = ttk.Treeview(root, columns=("size",), show="tree headings",
                                 selectmode="browse")
        self.tree.heading("#0", text="Name", anchor=tk.W)
        self.tree.heading("size", text="Size", anchor=tk.E)
        self.tree.column("#0", width=380)
        self.tree.column("size", width=100, anchor=tk.E)
        self.tree.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=4, pady=4)
        self.tree.bind("<Double-1>", self.on_double)

        bot = ttk.Frame(root, padding=4)
        bot.pack(side=tk.BOTTOM, fill=tk.X)
        self.prog = ttk.Progressbar(bot, length=160)
        self.prog.pack(side=tk.LEFT, padx=4)
        self.status = ttk.Label(bot, text="idle")
        self.status.pack(side=tk.LEFT)

        self.scan_ports()
        self.pump()

    # ---- port / connection ----
    def scan_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port["values"] = ports
        if ports and not self.port.get():
            self.port.set(ports[0])

    def toggle_conn(self):
        if self.link:
            self.link.close()
            self.link = None
            self.conn.config(text="Connect")
            self.status.config(text="disconnected")
            self.tree.delete(*self.tree.get_children())
            return
        p = self.port.get()
        if not p:
            self.status.config(text="no serial port selected")
            return
        try:
            self.link = Link(p)
            self.link.start()
            pong = op_ping(self.link)
        except Exception as e:
            self.link = None
            self.status.config(text="connect failed: %s" % e)
            return
        if not pong:
            self.link.close()
            self.link = None
            self.status.config(text="no PONG - is MSC mode active on the GCS?")
            return
        self.conn.config(text="Disconnect")
        self.status.config(text="connected: " + pong)
        self.path = "/"
        self.pathvar.set("/")
        self.refresh()

    # ---- navigation ----
    def join(self, name):
        base = self.path.rstrip("/")
        return (base + "/" + name) if base else "/" + name

    def go_up(self):
        if self.path.count("/") > 1:
            self.path = self.path.rsplit("/", 1)[0] or "/"
            self.pathvar.set(self.path)
            self.refresh()

    def nav_to(self, p):
        p = p.strip() or "/"
        if not p.startswith("/"):
            p = "/" + p
        self.path = p.rstrip("/") or "/"
        self.pathvar.set(self.path)
        self.refresh()

    def on_double(self, _evt):
        item = self.tree.focus()
        if not item:
            return
        kind = self.tree.item(item, "values")[0]
        name = self.tree.item(item, "text")
        if kind == "dir":
            self.path = self.join(name)
            self.pathvar.set(self.path)
            self.refresh()
        else:
            self.download()

    # ---- jobs (run off the UI thread; results pumped back via self.ui) ----
    def run_job(self, label, fn, done):
        if not self.link:
            self.status.config(text="not connected")
            return
        self.status.config(text=label + "...")
        threading.Thread(target=self._job, args=(label, fn, done), daemon=True).start()

    def _job(self, label, fn, done):
        try:
            result = fn()
            self.ui.put(("ok", done, result, label))
        except Exception as e:
            self.ui.put(("err", None, str(e), label))

    def pump(self):
        try:
            while True:
                kind, done, payload, label = self.ui.get_nowait()
                if kind == "err":
                    self.status.config(text="%s failed: %s" % (label, payload))
                else:
                    self.status.config(text="%s: ok" % label)
                    if done:
                        done(payload)
        except queue.Empty:
            pass
        self.root.after(100, self.pump)

    def refresh(self):
        def job():
            return op_list(self.link, self.path)

        def done(entries):
            self.tree.delete(*self.tree.get_children())
            for kind, name, size in sorted(entries,
                                           key=lambda e: (e[0] != "dir", e[1].lower())):
                self.tree.insert("", tk.END, text=name,
                                 values=("dir" if kind == "dir" else "file",
                                         "" if kind == "dir" else str(size)))

        self.run_job("list " + self.path, job, done)

    def upload(self):
        if not self.link:
            return
        f = filedialog.askopenfilename()
        if not f:
            return
        rpath = self.join(os.path.basename(f))

        def job():
            op_upload(self.link, f, rpath)

        self.run_job("upload " + os.path.basename(f), job, lambda _: self.refresh())

    def download(self):
        item = self.tree.focus()
        if not item:
            self.status.config(text="select a file first")
            return
        kind = self.tree.item(item, "values")[0]
        name = self.tree.item(item, "text")
        if kind != "file":
            self.status.config(text="double-click a folder to open it")
            return
        f = filedialog.asksaveasfilename(initialfile=name)
        if not f:
            return
        rpath = self.join(name)

        def job():
            op_download(self.link, rpath, f)

        self.run_job("download " + name, job, lambda _: None)

    def delete(self):
        item = self.tree.focus()
        if not item:
            return
        kind = self.tree.item(item, "values")[0]
        name = self.tree.item(item, "text")
        if not messagebox.askyesno("Delete", "Delete %s %s?" % (kind, name)):
            return
        rpath = self.join(name)

        def job():
            op_delete(self.link, rpath)

        self.run_job("delete " + name, job, lambda _: self.refresh())

    def mkdir(self):
        from tkinter import simpledialog
        name = simpledialog.askstring("New directory", "Directory name:")
        if not name:
            return
        rpath = self.join(name)

        def job():
            op_mkdir(self.link, rpath)

        self.run_job("mkdir " + name, job, lambda _: self.refresh())


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()