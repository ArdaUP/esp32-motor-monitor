"""Teşhis: RAW komutu ile ham ADXL bloklarını (LSB) kaydeder ve bozuk örnekleri arar.

Kullanım:
  tools/.venv/Scripts/python tools/raw_capture.py --label raw45 --duty 45 --blocks 8
  tools/.venv/Scripts/python tools/raw_capture.py --analyze data/raw45_...

Çıktı: data/<etiket>_<zaman>/raw.npz (x, y, z LSB; seq, ovr, odr, duty), log.txt
Analiz: blok başına eksen RMS (mg), aralık dışı (|v| > 4095) örnekler,
ardışık fark > 2000 LSB olan yerler, eksen ortalamaları (yerçekimi hangi eksende).
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from esp_serial import lines, open_port, send

ROOT = Path(__file__).resolve().parent.parent
BLK = 2048
MG = 3.9


def capture(a):
    out = ROOT / "data" / f"{a.label}_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "log.txt", "w", encoding="utf-8")
    ser = open_port(a.port)
    send(ser, f"RAW {a.duty:g} {a.blocks}")
    print(f"> RAW {a.duty:g} {a.blocks}")
    n = a.blocks * BLK
    x = np.zeros(n, np.int32); y = x.copy(); z = x.copy()
    seq, ovr, odr, status = [], [], 0.0, None
    nbroken = 0
    try:
        for s, is_cmd in lines(ser, timeout_s=180, idle_s=90):
            if not is_cmd:
                log.write(s + "\n")
                continue
            f = s.split(",")
            if f[0] == "#R":
                try:
                    i = int(f[1]); x[i], y[i], z[i] = int(f[2]), int(f[3]), int(f[4])
                except (ValueError, IndexError):
                    log.write("BOZUK SATIR: " + s + "\n")
                    nbroken += 1
                continue
            log.write(s + "\n")
            if f[0] == "#RAWHDR":
                odr = float(f[2])
            elif f[0] == "#RB":
                seq.append(int(f[2])); ovr.append(int(f[3]))
            elif f[0].startswith("#ERR"):
                print(s)
            elif f[0] in ("#DONE", "#ABORT"):
                status = f[0]
                break
    except (KeyboardInterrupt, TimeoutError) as e:
        print(f"Kesildi ({e!r}): STOP")
        send(ser, "STOP")
    finally:
        ser.close(); log.close()
    if status != "#DONE":
        sys.exit(f"Basarisiz: {status}")
    if nbroken:
        print(f"UYARI: {nbroken} bozuk #R satiri (o ornekler 0)")
    np.savez_compressed(out / "raw.npz", x=x, y=y, z=z, seq=seq, ovr=ovr, odr=odr, duty=a.duty)
    print(f"Kaydedildi: {out}")
    return out


def analyze(d):
    r = np.load(Path(d) / "raw.npz")
    print(f"duty {float(r['duty']):g}%  ODR {float(r['odr']):.1f}  seq {list(r['seq'])}  overrun {list(r['ovr'])}")
    nb = len(r["seq"])
    for ax in "xyz":
        v = r[ax].reshape(nb, BLK)
        print(f"  {ax}: ort (mg) " + " ".join(f"{m * MG:7.0f}" for m in v.mean(1)))
        print(f"  {ax}: rms (mg) " + " ".join(f"{s * MG:7.1f}" for s in v.std(1)))
    bad = 0
    for ax in "xyz":
        v = r[ax].astype(np.int64)
        oor = np.flatnonzero(np.abs(v) > 4095)
        dv = np.abs(np.diff(v))
        jmp = np.flatnonzero(dv > 2000)
        for i in oor:
            lo, hi = max(0, i - 2), min(len(v), i + 3)
            print(f"  ARALIK DISI {ax} blok {i // BLK} idx {i % BLK}: {v[i]} (0x{v[i] & 0xFFFF:04X}) "
                  f"komsular {list(v[lo:hi])}  (fark {v[i] - np.median(v[lo:hi]):+.0f})")
            bad += 1
        for i in jmp:
            if abs(v[i]) > 4095 or abs(v[i + 1]) > 4095:
                continue
            print(f"  SICRAMA {ax} blok {i // BLK} idx {i % BLK}: {v[i]} -> {v[i + 1]}")
            bad += 1
    print(f"Toplam supheli: {bad}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", default="raw")
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--duty", type=float, default=45)
    ap.add_argument("--blocks", type=int, default=8)
    ap.add_argument("--analyze")
    a = ap.parse_args()
    analyze(a.analyze if a.analyze else capture(a))


if __name__ == "__main__":
    main()
