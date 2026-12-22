"""Darbe testi: IMPACT komutunu gönderir, ham veriyi kaydeder, doğal frekans ve
sönüm oranını hesaplar.

Kullanım:
  tools/.venv/Scripts/python tools/impact.py --label darbe_1 [--port COM3] [--tries 1]
  tools/.venv/Scripts/python tools/impact.py --analyze data/<klasör>   (sadece analiz)

--tries N: #TIMEOUT gelirse (10 s içinde vuruş yok) N kereye kadar yeniden kurar.

Analiz (X ekseni, dikey):
  1. DC: tetik öncesi (0.1 s) ortalama çıkarılır. FIFO okuma artefaktı (ODR/16 ≈ 96 Hz
     ve katları, 16 örnek periyotlu) tetikten 0.6 s sonrasından kestirilen 16 örneklik
     ortalama dalga şekli çıkarılarak temizlenir.
  2. fn: tetikten sonraki sinyalin FFT'si (8192 noktaya sıfır dolgulu, pencere yok:
     sönümlü serbest titreşim zaten sıfıra iner), 5 Hz üstü en büyük tepe,
     parabolik enterpolasyon.
  3. Bant geçiren: 4. derece Butterworth, [0.7 fn, 1.3 fn], filtfilt (faz kaymasız).
  4. Logaritmik azalma: filtrelenmiş sinyalin ardışık pozitif tepeleri (en büyük
     tepeden başlayarak, gürültü tabanının 4 katı ve ilk tepenin %5'i üstündekiler),
     ln(A_i) = ln(A_0) - δ·i doğrusal uydurma. ζ = δ / sqrt(4π² + δ²).
     Kontrol: Hilbert zarfına ln(zarf) = c - ζ·ωn·t uydurması.
Çıktı: data/<etiket>_<zaman>/raw.csv, impact.png, result.txt
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.signal import butter, find_peaks, hilbert, sosfiltfilt

ROOT = Path(__file__).resolve().parent.parent
C_RAW, C_FILT, C_ENV = "#9c9c9c", "#257de0", "#f47230"
TEXT2 = "#666666"
ARTIFACT_PERIOD = 16      # = ADXL345_FIFO_WATERMARK (örnek)

plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 150, "font.size": 9,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
    "axes.edgecolor": "#999999", "xtick.color": TEXT2, "ytick.color": TEXT2,
})


def capture(port, tries):
    from esp_serial import lines, open_port, send
    ser = open_port(port)
    try:
        for attempt in range(1, tries + 1):
            send(ser, "IMPACT")
            odr = trig = gaps = None
            rows = []
            status = None
            for s, is_cmd in lines(ser, timeout_s=40, idle_s=20):
                if not is_cmd:
                    continue
                f = s.split(",")
                tag = f[0]
                if tag == "#ARMED":
                    print(f"#ARMED (deneme {attempt}/{tries}, esik {f[2]} mg): KIRISIN UCUNA BIR KEZ VURUN",
                          flush=True)
                elif tag == "#ODR":
                    odr, n, trig, gaps = float(f[1]), int(f[2]), int(f[3]), int(f[4])
                    print(f"Tetik geldi: {n} ornek, ODR {odr:.1f} Hz, bosluk {gaps}", flush=True)
                elif tag == "#RAW":
                    rows.append([float(v) for v in f[1:5]])
                elif tag.startswith("#ERR"):
                    print("HATA: " + s, flush=True)
                    status = "#ERR"
                    break
                elif tag in ("#DONE", "#TIMEOUT", "#ABORT"):
                    status = tag
                    break
            if status == "#DONE":
                return odr, trig, gaps, np.array(rows)
            if status == "#TIMEOUT":
                print("#TIMEOUT: 10 s icinde vurus algilanmadi", flush=True)
                continue
            sys.exit(f"Darbe testi basarisiz ({status})")
        sys.exit("Vurus algilanmadi, deneme hakki bitti")
    finally:
        ser.close()


def analyze(folder: Path, label: str):
    d = pd.read_csv(folder / "raw.csv")
    meta = dict(line.split("=", 1) for line in (folder / "meta.txt").read_text().split())
    fs = float(meta["odr"])
    trig = int(meta["trig"])
    gaps = int(meta.get("gaps", 0))
    x = d["x_mg"].to_numpy()
    t = (np.arange(len(x)) - trig) / fs

    pre = x[:trig] if trig >= 20 else x[-int(0.3 * fs):]
    x = x - pre.mean()

    # FIFO okuma artefaktı: ODR/16 (~96 Hz) ve katları, her 16 örnekte birebir
    # tekrar eder. Tetikten >= 0.6 s sonraki sakin bölgeden 16 örneklik ortalama
    # dalga şekli (faz = indeks mod 16) çıkarılır. Kayıtta boşluk yoksa faz sabittir.
    q0 = trig + int(0.6 * fs)
    if gaps == 0 and len(x) - q0 >= 16 * 20:
        ph = np.arange(len(x)) % ARTIFACT_PERIOD
        tpl = np.array([x[q0:][ph[q0:] == p].mean() for p in range(ARTIFACT_PERIOD)])
        x = x - tpl[ph]
    post = x[trig:]

    # --- fn ---
    nfft = 8192
    spec = np.abs(np.fft.rfft(post, nfft)) * 2 / len(post)
    fr = np.fft.rfftfreq(nfft, 1 / fs)
    band = (fr > 5) & (fr < fs / 2 - 10)
    k = np.argmax(np.where(band, spec, 0))
    if 0 < k < len(spec) - 1:
        a, b, c = np.log(spec[k - 1:k + 2] + 1e-12)
        p = 0.5 * (a - c) / (a - 2 * b + c)
    else:
        p = 0.0
    fn = (k + p) * fs / nfft

    # --- bant geçiren + zarf ---
    lo, hi = 0.7 * fn, min(1.3 * fn, 0.95 * fs / 2)
    sos = butter(4, [lo, hi], btype="bandpass", fs=fs, output="sos")
    xf = sosfiltfilt(sos, x)
    env = np.abs(hilbert(xf))

    # --- ardışık tepeler ---
    xp = xf[trig:]
    pk, _ = find_peaks(xp, distance=max(1, int(0.6 * fs / fn)))
    tail = xp[-int(0.3 * fs):]                       # son 0.3 s: sönmüş, gürültü
    noise = np.sqrt(np.mean(tail ** 2)) if len(tail) else 0.0
    i0 = int(np.argmax(xp[pk])) if len(pk) else 0
    pk = pk[i0:]
    amp = xp[pk]
    thr = max(4 * noise, 0.05 * amp[0]) if len(amp) else 0
    keep = np.flatnonzero(amp < thr)
    n_use = keep[0] if len(keep) else len(amp)
    pk, amp = pk[:n_use], amp[:n_use]

    res = {"label": label, "fs": fs, "fn": fn, "n_peaks": len(pk), "noise_mg": noise,
           "band_lo": lo, "band_hi": hi}
    if len(pk) >= 3:
        i = np.arange(len(pk))
        slope, icpt = np.polyfit(i, np.log(amp), 1)
        delta = -slope
        delta2 = np.log(amp[0] / amp[-1]) / (len(pk) - 1)
        zeta = delta / np.sqrt(4 * np.pi ** 2 + delta ** 2)
        # zarf uydurması aynı aralıkta
        s0, s1 = trig + pk[0], trig + pk[-1]
        tt = np.arange(s0, s1) / fs
        es, _ = np.polyfit(tt, np.log(env[s0:s1] + 1e-9), 1)
        zeta_env = -es / (2 * np.pi * fn)
        fd_peaks = (len(pk) - 1) * fs / (pk[-1] - pk[0])
        res.update(delta=delta, delta_2pt=delta2, zeta=zeta, zeta_env=zeta_env,
                   fd_peaks=fd_peaks, A0=float(amp[0]), An=float(amp[-1]))
    else:
        slope = icpt = None
        res.update(delta=np.nan, zeta=np.nan, zeta_env=np.nan)

    # --- grafik ---
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), constrained_layout=True)
    ax = axs[0]
    ax.plot(t, x, color=C_RAW, lw=0.8, label="X ham (DC çıkarılmış)")
    ax.plot(t, xf, color=C_FILT, lw=1.2, label=f"bant geçiren {lo:.0f}-{hi:.0f} Hz")
    ax.plot(t, env, color=C_ENV, lw=2, label="zarf (Hilbert)")
    if len(pk):
        ax.plot(t[trig + pk], amp, "o", ms=4, color="#191919", label="kullanılan tepeler")
    ax.set_xlabel("Zaman (s, 0 = tetik)")
    ax.set_ylabel("İvme (mg)")
    ax.set_title(f"Darbe yanıtı - X (dikey) ({label})", loc="left")
    ax.legend(frameon=False, fontsize=8, loc="upper right")

    ax = axs[1]
    tz = t[trig:]
    w = (tz >= 0) & (tz <= max(0.25, (pk[-1] / fs * 1.3) if len(pk) else 0.5))
    ax.plot(tz[w], xf[trig:][w], color=C_FILT, lw=1.2)
    ax.plot(tz[w], env[trig:][w], color=C_ENV, lw=2)
    if slope is not None:
        ax.plot(pk / fs, np.exp(icpt + slope * np.arange(len(pk))), "--", color="#191919", lw=1,
                label=f"üstel uydurma: δ = {res['delta']:.4f}, ζ = {res['zeta']:.4f}")
        ax.legend(frameon=False, fontsize=8, loc="upper right")
    ax.set_xlabel("Zaman (s)")
    ax.set_ylabel("İvme (mg)")
    ax.set_title("Sönüm bölgesi (yakın görünüm)", loc="left")

    ax = axs[2]
    ax.plot(fr, spec, color=C_FILT, lw=1.2)
    ax.axvline(fn, color=C_ENV, lw=1, ls="--")
    ax.text(fn, spec.max(), f"  fn = {fn:.1f} Hz", color="#191919", va="top")
    ax.set_xlim(0, fs / 2)
    ax.set_xlabel("Frekans (Hz)")
    ax.set_ylabel("Genlik (mg)")
    ax.set_title("FFT (tetik sonrası, X)", loc="left")
    fig.savefig(folder / "impact.png")
    plt.close(fig)

    txt = "\n".join(f"{k}={v:.6g}" if isinstance(v, float) else f"{k}={v}" for k, v in res.items())
    (folder / "result.txt").write_text(txt + "\n", encoding="utf-8")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label")
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--tries", type=int, default=1)
    ap.add_argument("--analyze", help="var olan klasörü yeniden analiz et")
    a = ap.parse_args()

    if a.analyze:
        folder = Path(a.analyze)
        label = folder.name
    else:
        if not a.label:
            sys.exit("--label gerekli")
        odr, trig, gaps, raw = capture(a.port, a.tries)
        folder = ROOT / "data" / f"{a.label}_{datetime.now():%Y%m%d_%H%M%S}"
        folder.mkdir(parents=True, exist_ok=True)
        df = pd.DataFrame(raw, columns=["i", "x_mg", "y_mg", "z_mg"])
        df["i"] = df["i"].astype(int)
        df.insert(1, "t_s", (df["i"] - trig) / odr)
        df.to_csv(folder / "raw.csv", index=False, float_format="%.5f")
        (folder / "meta.txt").write_text(f"odr={odr}\ntrig={trig}\ngaps={gaps}\nlabel={a.label}\n")
        label = a.label
        if gaps:
            print(f"UYARI: kayitta {gaps} bosluk (blok atlama/overrun) var")

    r = analyze(folder, label)
    print(f"fn = {r['fn']:.2f} Hz")
    if np.isfinite(r["zeta"]):
        print(f"delta (log azalma, {r['n_peaks']} tepe) = {r['delta']:.4f}  (iki nokta: {r['delta_2pt']:.4f})")
        print(f"zeta = {r['zeta']:.4f}  (zarf uydurmasi: {r['zeta_env']:.4f}), "
              f"tepelerden fd = {r['fd_peaks']:.2f} Hz")
    else:
        print(f"zeta hesaplanamadi: yeterli tepe yok ({r['n_peaks']})")
    print(f"Kayit: {folder}")


if __name__ == "__main__":
    main()
