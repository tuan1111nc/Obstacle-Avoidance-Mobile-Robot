"""
bt_controller.py - Dieu khien xe xe_dua bang Bluetooth (HC-06 / JDY-31) tu laptop.

Cai dat (chi can pyserial, tkinter co san trong Python):
    pip install pyserial

Chay (dung cong COM cua Bluetooth, toc do khop USART6 trong firmware):
    python bt_controller.py COM3 9600

Phim (giu phim de chay, tha de dung):
    W tien   S lui   A quay trai   D quay phai   Q cong trai   E cong phai
    X dung ngay   T bat/tat log tren xe   ESC thoat

Firmware dung xe neu khong nhan lenh qua 400 ms, nen script gui lap moi 100 ms
khi dang giu phim. Khi tha phim, script gui X mot lan.
"""
import sys
import tkinter as tk

import serial

KEY_CMD = {"w": b"W", "s": b"S", "a": b"A", "d": b"D", "q": b"Q", "e": b"E"}
SEND_PERIOD_MS = 100      # nho hon 400 ms cua firmware
RELEASE_DEBOUNCE_MS = 60  # bo qua nhip nha/an lai do auto-repeat cua Windows


class Controller:
    def __init__(self, root, ser):
        self.root = root
        self.ser = ser
        self.held = []          # cac phim dang giu, phim cuoi cung la lenh hien tai
        self.pending = {}       # phim dang cho xac nhan da tha
        self.current = None     # lenh da gui gan nhat

        root.title("xe_dua controller")
        self.label = tk.Label(root, text="", font=("Consolas", 13), width=46, justify="left")
        self.label.pack(padx=12, pady=12)
        self.info = tk.Label(root, text="W/S/A/D/Q/E giu de chay, X dung, T log, ESC thoat",
                             font=("Consolas", 10))
        self.info.pack(padx=12, pady=(0, 12))

        root.bind("<KeyPress>", self.on_press)
        root.bind("<KeyRelease>", self.on_release)
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.tick()

    def on_press(self, e):
        k = e.keysym.lower()
        if k == "escape":
            self.quit()
            return
        if k == "x":
            self.ser.write(b"X")
            return
        if k == "t":
            self.ser.write(b"T")
            return
        if k in KEY_CMD:
            if k in self.pending:
                self.root.after_cancel(self.pending.pop(k))
            if k not in self.held:
                self.held.append(k)

    def on_release(self, e):
        k = e.keysym.lower()
        if k in KEY_CMD and k in self.held and k not in self.pending:
            self.pending[k] = self.root.after(RELEASE_DEBOUNCE_MS, lambda: self._really_release(k))

    def _really_release(self, k):
        self.pending.pop(k, None)
        if k in self.held:
            self.held.remove(k)

    def tick(self):
        if self.held:
            cmd = KEY_CMD[self.held[-1]]
            self.ser.write(cmd)
            self.current = cmd
        elif self.current is not None:
            self.ser.write(b"X")
            self.current = None
        shown = self.current.decode() if self.current else "-"
        self.label.config(text=f"Lenh dang gui: {shown}")
        self.root.after(SEND_PERIOD_MS, self.tick)

    def quit(self):
        try:
            self.ser.write(b"X")  # dam bao xe dung khi thoat
        finally:
            self.ser.close()
            self.root.destroy()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
    ser = serial.Serial(port, baud, timeout=0)
    root = tk.Tk()
    Controller(root, ser)
    root.mainloop()


if __name__ == "__main__":
    main()
