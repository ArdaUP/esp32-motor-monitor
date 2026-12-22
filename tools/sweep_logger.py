"""Hız taraması: SWEEP komutunu gönderir, sonuçları kaydeder.

Kullanım:
  tools/.venv/Scripts/python tools/sweep_logger.py --label saglam_1
  [--port COM3] [--start 40 --end 100 --step 2.5 --settle 2000 --blocks 3]

Çıktı: data/<etiket>_<YYYYmmdd_HHMMSS>/
  steps.csv    : kademe başına duty, RPM ort/std, ODR, df, RMS ve 1X/2X/3X/6X (mg)
  spectra.npz  : spec [kademe, eksen(X,Y,Z), 1024] (mg, güç ortalaması), freqs [kademe, 1024],
                 rpm, duty, df, label
  log.txt      : ham seri çıktı
Ctrl+C: STOP gönderir (motor durur).
"""
import argparse
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

from esp_serial import lines, open_port, send

ROOT = Path(__file__).resolve().parent.parent
AXES = "XYZ"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True)
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--start", type=float, default=40.0)
    ap.add_argument("--end", type=float, default=100.0)
    ap.add_argument("--step", type=float, default=2.5)
    ap.add_argument("--settle", type=int, default=2000, help="ms")
    ap.add_argument("--blocks", type=int, default=3)
    a = ap.parse_args()

    CMD_TIMEOUT_S = 20  # bu kadar sure '#' satiri yoksa (reset/takilma) STOP
    nsteps = int(math.floor((a.end - a.start) / a.step + 1e-4)) + 1
    est_s = nsteps * (a.settle / 1000 + (a.blocks + 1.5) * 1.34 + 0.4) + 20
    out = ROOT / "data" / f"{a.label}_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "log.txt", "w", encoding="utf-8")

    ser = open_port(a.port)
    cmd = f"SWEEP {a.start:g} {a.end:g} {a.step:g} {a.settle} {a.blocks}"
    print(f"> {cmd}   ({nsteps} kademe, tahmini {est_s / 60:.1f} dk)")
    send(ser, cmd)

    header = None
    steps = []
    specs = {}  # (idx, eksen) -> np.array
    status = None
    t0 = time.time()
    t_cmd = t0  # son '#' satirinin zamani
    try:
        for s, is_cmd in lines(ser, timeout_s=est_s * 2 + 60, idle_s=a.settle / 1000 + 40):
            log.write(s + "\n")
            now = time.time()
            if "Brownout" in s or "rst:0x" in s:
                raise TimeoutError("kart resetlendi: " + s[:60])
            if not is_cmd:
                if now - t_cmd > CMD_TIMEOUT_S:
                    raise TimeoutError(f"{CMD_TIMEOUT_S} s komut satiri gelmedi")
                continue
            t_cmd = now
            f = s.split(",")
            tag = f[0]
            if tag == "#HDR":
                header = f[1:]
            elif tag == "#STEP":
                vals = [float(x) for x in f[1:]]
                steps.append(vals)
                d = dict(zip(header, vals))
                print(f"  [{len(steps):3d}/{nsteps}] duty {d['duty']:6.2f}%  RPM {d['rpm_mean']:7.1f}"
                      f" ±{d['rpm_std']:5.1f}  rms X/Y/Z {d['rmsX']:.1f}/{d['rmsY']:.1f}/{d['rmsZ']:.1f} mg"
                      f"  ({time.time() - t0:.0f} s)")
            elif tag == "#SPEC":
                specs[(int(f[1]), f[2])] = np.array(f[3:], dtype=np.float32)
            elif tag in ("#SWEEP",):
                print("  " + s)
            elif tag.startswith("#ERR"):
                print("  HATA: " + s)
            elif tag in ("#DONE", "#ABORT"):
                status = tag
                break
    except KeyboardInterrupt:
        print("\nCtrl+C: STOP gonderiliyor")
        send(ser, "STOP")
        status = "#ABORT"
    except TimeoutError as e:
        print(f"Zaman asimi ({e}): STOP gonderiliyor")
        send(ser, "STOP")
        status = "#TIMEOUT"
    finally:
        ser.close()
        log.close()

    if not steps:
        sys.exit(f"Veri yok ({status}). Kayit: {out}")

    df = pd.DataFrame(steps, columns=header)
    df["idx"] = df["idx"].astype(int)
    df.to_csv(out / "steps.csv", index=False, float_format="%.4f")

    idx = df["idx"].to_numpy()
    spec = np.full((len(idx), 3, 1024), np.nan, dtype=np.float32)
    for r, i in enumerate(idx):
        for ax_i, ax in enumerate(AXES):
            v = specs.get((i, ax))
            if v is not None and v.size == 1024:
                spec[r, ax_i] = v
    freqs = df["df"].to_numpy()[:, None] * np.arange(1024)[None, :]
    np.savez_compressed(out / "spectra.npz", spec=spec, freqs=freqs,
                        rpm=df["rpm_mean"].to_numpy(), duty=df["duty"].to_numpy(),
                        df=df["df"].to_numpy(), label=a.label)
    print(f"{status}: {len(df)} kademe kaydedildi -> {out}")


if __name__ == "__main__":
    main()
