"""COM portu dinle, kartı DTR/RTS ile resetle, panic backtrace'i addr2line ile çöz.

Kullanım: python serial_capture.py [süre_sn] [port] [baud=921600]
"""
import re
import subprocess
import sys
import time

import serial

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
PORT = sys.argv[2] if len(sys.argv) > 2 else "COM3"
ELF = "C:/esp-projeler/motor_monitor/build/motor_monitor.elf"
ADDR2LINE = ("C:/Espressif/tools/xtensa-esp-elf/esp-14.2.0_20260121/"
             "xtensa-esp-elf/bin/xtensa-esp32s3-elf-addr2line.exe")

ser = serial.Serial()
ser.port = PORT
ser.baudrate = int(sys.argv[3]) if len(sys.argv) > 3 else 921600
ser.timeout = 0.1
ser.dtr = False
ser.rts = False
ser.open()

# Reset: EN (RTS) düşük, IO0 (DTR) yüksek tut -> normal açılış
ser.dtr = False
ser.rts = True
time.sleep(0.1)
ser.rts = False

buf = bytearray()
t_end = time.time() + DURATION
while time.time() < t_end:
    buf += ser.read(4096)
ser.close()

text = buf.decode("utf-8", errors="replace")
sys.stdout.write(text)

addrs = []
for line in text.splitlines():
    if "Backtrace:" in line or "PC" in line and "0x4" in line:
        addrs += re.findall(r"0x4[0-9a-fA-F]{7}", line)
seen = []
for a in addrs:
    if a not in seen:
        seen.append(a)

if seen:
    print("\n===== addr2line =====")
    out = subprocess.run([ADDR2LINE, "-pfiaC", "-e", ELF] + seen[:40],
                         capture_output=True, text=True)
    print(out.stdout)
    print(out.stderr)

n_rst = text.count("rst:")
n_fft = len(re.findall(r"^.*FFT #", text, re.M))
print(f"===== özet: rst sayısı={n_rst}, FFT satırı={n_fft}, "
      f"panic={'Guru Meditation' in text or 'abort()' in text or 'Stack' in text} =====")
