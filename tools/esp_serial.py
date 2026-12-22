"""ESP32 seri bağlantısı (sweep_logger.py ve impact.py ortak).

Port açılırken DTR/RTS düşük tutulur: kart resetlenmez (CH340 otomatik reset
devresi). Kart açık ve ODR ölçülmüş olmalı (açılıştan ~10 s sonra).
"""
import sys
import time

import serial

BAUD = 921600


def open_port(port: str) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = BAUD
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        sys.exit(f"{port} acilamadi: {e}\n(idf.py monitor acik mi? Kapatin: Ctrl+T, X)")
    time.sleep(0.1)
    ser.reset_input_buffer()
    return ser


def send(ser: serial.Serial, line: str) -> None:
    ser.write((line.strip() + "\n").encode("ascii"))
    ser.flush()


def lines(ser: serial.Serial, timeout_s: float, idle_s: float | None = None):
    """Satır üreteci. Toplam timeout_s veya idle_s boyunca veri yoksa biter
    (TimeoutError). Sadece '#' ile başlayan satırlar döner; diğerleri (log)
    ikinci değer olarak False ile döner."""
    t_end = time.time() + timeout_s
    t_last = time.time()
    buf = b""
    while True:
        now = time.time()
        if now > t_end:
            raise TimeoutError("toplam sure asildi")
        if idle_s is not None and now - t_last > idle_s:
            raise TimeoutError(f"{idle_s:.0f} s veri gelmedi")
        chunk = ser.read(65536 if ser.in_waiting > 65536 else max(1, ser.in_waiting))
        if not chunk:
            continue
        t_last = now
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            s = raw.decode("utf-8", errors="replace").strip()
            if not s:
                continue
            yield s, s.startswith("#")
