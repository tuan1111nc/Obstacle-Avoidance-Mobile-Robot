"""
bt_term.py - Terminal Bluetooth thay PuTTY cho xe xe_dua (Windows).

    python bt_term.py            # tu tim cong Bluetooth SPP, 9600
    python bt_term.py COM5       # chi dinh cong
    python bt_term.py COM5 115200

- Tu tim cong "Standard Serial over Bluetooth link" (cong OUTGOING, co dia chi MAC).
- Mat ket noi (loi 121, xe reset, het pin...) thi tu noi lai, khong can bam gi.
- Moi phim go duoc gui ngay 1 ky tu (giong PuTTY): menu test 0-8, T bat/tat telemetry...
- Toan bo du lieu nhan duoc luu vao logs/bt_<ngay_gio>.txt (co moc thoi gian tung dong).
- Ctrl+Q hoac Ctrl+C: thoat.  Ctrl+L: xoa man hinh.
"""
import datetime
import msvcrt
import os
import re
import sys
import threading
import time

import serial
import serial.tools.list_ports

SPP_UUID = "00001101-0000-1000-8000-00805F9B34FB"
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LOG_DIR = os.path.join(ROOT, "logs")


def find_bt_ports():
    """Cong Bluetooth SPP outgoing: hwid chua MAC khac 000000000000."""
    found = []
    for p in serial.tools.list_ports.comports():
        hw = (p.hwid or "").upper()
        if "BTHENUM" not in hw:
            continue
        m = re.search(r"&([0-9A-F]{12})_", hw)
        mac = m.group(1) if m else ""
        if mac and mac != "0" * 12:
            found.append(p.device)
    return found


class Term:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = None
        self.lock = threading.Lock()
        self.running = True
        os.makedirs(LOG_DIR, exist_ok=True)
        name = datetime.datetime.now().strftime("bt_%Y%m%d_%H%M%S.txt")
        self.log_path = os.path.join(LOG_DIR, name)
        self.log = open(self.log_path, "a", encoding="utf-8", buffering=1)
        self.line_start = True

    def status(self, msg):
        sys.stdout.write(f"\n\x1b[36m[{msg}]\x1b[0m\n")
        sys.stdout.flush()
        self.log.write(f"\n# {datetime.datetime.now():%H:%M:%S} {msg}\n")
        self.line_start = True

    def connect_loop(self):
        """Mo cong, neu loi thi thu lai moi 1 s cho toi khi duoc."""
        tries = 0
        while self.running:
            port = self.port or (find_bt_ports() or [None])[0]
            if port is None:
                if tries == 0:
                    self.status("Khong thay cong Bluetooth nao. Da pair xe chua? Dang cho...")
            else:
                if tries == 0:
                    self.status(f"Dang ket noi {port} @ {self.baud}...")
                try:
                    s = serial.Serial(port, self.baud, timeout=0.1, write_timeout=1)
                    with self.lock:
                        self.ser = s
                    self.status(f"Da ket noi {port}. Log: {self.log_path}")
                    return
                except (serial.SerialException, OSError):
                    pass
            tries += 1
            time.sleep(1.0)

    def drop(self, why):
        with self.lock:
            s, self.ser = self.ser, None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
            self.status(f"Mat ket noi ({why}). Tu noi lai...")

    def reader(self):
        while self.running:
            with self.lock:
                s = self.ser
            if s is None:
                self.connect_loop()
                continue
            try:
                data = s.read(256)
            except (serial.SerialException, OSError) as e:
                self.drop(e.__class__.__name__)
                continue
            if not data:
                continue
            text = data.decode("ascii", errors="replace")
            sys.stdout.write(text.replace("\r\n", "\n").replace("\r", ""))
            sys.stdout.flush()
            for ch in text:
                if ch == "\r":
                    continue
                if self.line_start:
                    self.log.write(f"{datetime.datetime.now():%H:%M:%S.%f}"[:-3] + " ")
                    self.line_start = False
                self.log.write(ch)
                if ch == "\n":
                    self.line_start = True

    def send(self, b):
        with self.lock:
            s = self.ser
        if s is None:
            return
        try:
            s.write(b)
        except (serial.SerialException, OSError) as e:
            self.drop(e.__class__.__name__)

    def run(self):
        os.system("")  # bat ma mau ANSI tren console Windows
        print("bt_term: Ctrl+Q thoat, Ctrl+L xoa man hinh. Phim go duoc gui ngay.")
        threading.Thread(target=self.reader, daemon=True).start()
        try:
            while self.running:
                if not msvcrt.kbhit():
                    time.sleep(0.01)
                    continue
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):   # phim mui ten/F1..: bo qua
                    msvcrt.getwch()
                    continue
                if ch in ("\x11", "\x03"):  # Ctrl+Q, Ctrl+C
                    break
                if ch == "\x0c":            # Ctrl+L
                    os.system("cls")
                    continue
                self.send(ch.encode("ascii", errors="ignore"))
        except KeyboardInterrupt:
            pass
        self.running = False
        with self.lock:
            if self.ser is not None:
                self.ser.close()
        self.log.close()
        print(f"\nDa thoat. Log da luu: {self.log_path}")


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else None
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
    Term(port, baud).run()


if __name__ == "__main__":
    main()
