"""Dengesiz taramada 1X genliğinin RPM'e bağlılığı ve rezonans büyütmesi.

- dengesiz_isk, duty %45–97.5, X1X ve Z1X (3 blok güç ortalaması, mg).
- Model a·RPM^n, sadece %45–65 kademeleriyle log uzayda kalibre (a = geometrik
  ortalama A/RPM^n). n = 2 (istenen model) ve n = 4 (referans: rezonans altında
  dengesizlik kuvveti ∝ ω², yerdeğiştirme ∝ ω², ivme ∝ ω⁴).
- Oran = ölçülen / model.
- Ek: tek serbestlik dereceli yapı modeli A = c·ω⁴ / sqrt((1-r²)² + (2ζr)²),
  r = f/fn, tüm aralıkta log uzayda uydurma → fn tahmini (fn aralık dışındaysa
  zayıf belirlenir).
- Sağlam taramalarda (isk2, isk3) X ve Y için yapısal (RPM'den bağımsız) tepe
  kontrolü: her kademenin dB spektrumundan kendi medyanı (20–700 Hz) çıkarılır,
  kademeler üzerinden medyan alınır (hareket eden order çizgileri bastırılır);
  ODR/16 artefaktı (96.4 Hz ve katları ±3 Hz) maskelenir.

Çıktı: data/anomaly/slide_rezonans.png (tek panel, log-log, ölçülen + a·RPM⁴), rezonans.csv (RPM² ve RPM⁴ oranları), konsol raporu.
Kullanım: tools/.venv/Scripts/python tools/rezonans.py
"""
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

ROOT = os.path.join(os.path.dirname(__file__), "..")
DATA = os.path.join(ROOT, "data")
OUT = os.path.join(DATA, "anomaly")
CAL = (45.0, 65.0)
RANGE = (45.0, 97.5)
ONSET = 1.5          # oran bu değeri geçip aralık sonuna kadar üstünde kalırsa "belirgin"


def run_dir(label):
    d = sorted(glob.glob(os.path.join(DATA, label + "_2*")))
    assert len(d) == 1, d
    return d[0]


def fit_power(rpm, a, n, cal):
    return np.exp(np.mean(np.log(a[cal] / rpm[cal] ** n)))


def sdof_fit(f, a):
    """log A = log c + 4 log f - 0.5 log((1-r²)² + (2ζr)²)"""
    def res(p):
        lc, fn, z = p
        r = f / fn
        return lc + 4 * np.log(f) - 0.5 * np.log((1 - r ** 2) ** 2 + (2 * z * r) ** 2) - np.log(a)
    best = None
    for fn0 in (130, 150, 200, 300):
        s = least_squares(res, [np.log(a[0] / f[0] ** 4), fn0, 0.1],
                          bounds=([-50, f.max() * 0.5, 0.005], [50, 2000, 1.0]))
        if best is None or s.cost < best.cost:
            best = s
    return best


def onset(rpm, ratio, thr):
    above = ratio > thr
    for i in range(len(rpm)):
        if above[i:].all():
            return i
    return None


def structural_check(label):
    d = run_dir(label)
    z = np.load(os.path.join(d, "spectra.npz"))
    spec, freqs = z["spec"], z["freqs"]
    duty = z["duty"]
    keep = duty >= RANGE[0]            # ilk kademeler hariç (aynı aralık)
    out = {}
    for ai, an in ((0, "X"), (1, "Y")):
        f = freqs[keep][0]
        rows = []
        for s_, fr in zip(spec[keep, ai], freqs[keep]):
            db = 20 * np.log10(np.maximum(np.interp(f, fr, s_), 1e-3))
            band = (f >= 20) & (f <= 700)
            rows.append(db - np.median(db[band]))
        prof = np.median(np.array(rows), axis=0)
        art = np.zeros_like(f, bool)
        for k in range(1, 8):
            art |= np.abs(f - 96.4 * k) < 3
        def mx(lo, hi):
            m = (f >= lo) & (f <= hi) & ~art
            i = np.argmax(np.where(m, prof, -np.inf))
            return f[i], prof[i], np.median(prof[m])
        out[an] = dict(peak=mx(100, 160), base_lo=mx(60, 95), base_hi=mx(160, 250), f=f, prof=prof)
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    df = pd.read_csv(os.path.join(run_dir("dengesiz_isk"), "steps.csv"))
    df = df[(df.duty >= RANGE[0]) & (df.duty <= RANGE[1])].sort_values("rpm_mean").reset_index(drop=True)
    rpm = df.rpm_mean.values
    fr = rpm / 60.0
    cal = ((df.duty >= CAL[0]) & (df.duty <= CAL[1])).values

    res = {"duty": df.duty.values, "rpm": rpm, "f_rot": fr}
    print("Dengesiz taramasi: %d kademe (%%%.1f-%.1f), kalibrasyon %%%g-%g (%d kademe, %.0f-%.0f RPM)"
          % (len(df), RANGE[0], RANGE[1], CAL[0], CAL[1], cal.sum(), rpm[cal].min(), rpm[cal].max()))
    fits = {}
    for col in ("X1X", "Z1X"):
        a = df[col].values
        for n in (2, 4):
            k = fit_power(rpm, a, n, cal)
            ratio = a / (k * rpm ** n)
            res["%s_n%d_model" % (col, n)] = k * rpm ** n
            res["%s_n%d_oran" % (col, n)] = ratio
            i0 = onset(rpm, ratio, ONSET)
            print("  %s RPM^%d: kalibrasyon araliginda oran %.2f-%.2f; tum aralik %.2f-%.2f; "
                  "oran>%.1f kalici baslangic: %s"
                  % (col, n, ratio[cal].min(), ratio[cal].max(), ratio.min(), ratio.max(), ONSET,
                     "yok" if i0 is None else "%.0f RPM (%.1f Hz, %%%g)" % (rpm[i0], fr[i0], df.duty[i0])))
            fits[(col, n)] = (k, ratio, i0)
        # Yerel üs: log-log eğim (komşu kademeler arası, 3 noktalı)
        sl = np.gradient(np.log(a), np.log(rpm))
        res["%s_egim" % col] = sl
        print("  %s yerel us d(logA)/d(logRPM): kalibrasyon medyani %.1f, ust yari (>%.0f RPM) medyani %.1f"
              % (col, np.median(sl[cal]), np.median(rpm), np.median(sl[rpm > np.median(rpm)])))
        s = sdof_fit(fr, a)
        lc, fn, zt = s.x
        rms = np.sqrt(np.mean(s.fun ** 2))
        print("  %s SDOF (c*w^4*H) uydurma: fn = %.0f Hz (%.0f RPM), zeta = %.3f, log artik rms %.3f"
              % (col, fn, fn * 60, zt, rms))
        fits[(col, "sdof")] = (fn, zt)
    pd.DataFrame(res).to_csv(os.path.join(OUT, "rezonans.csv"), index=False, float_format="%.4g")

    # --- Sağlam: yapısal tepe kontrolü ---
    print("\nSaglam taramalar, kademe-normalize medyan spektrum (dB, kademe medyanina gore; 96.4 Hz katlari maskeli):")
    for lab in ("saglam_isk2", "saglam_isk3"):
        sc = structural_check(lab)
        for an in ("X", "Y"):
            p = sc[an]
            print("  %s %s: 100-160 Hz maks %+.1f dB @ %.1f Hz (bant medyani %+.1f) | 60-95 Hz medyan %+.1f | 160-250 Hz medyan %+.1f"
                  % (lab, an, p["peak"][1], p["peak"][0], p["peak"][2], p["base_lo"][2], p["base_hi"][2]))

    # --- Grafik ---
    # Sunum grafiği: tek panel, log-log, ölçülen (nokta) + a·RPM⁴ modeli (%45–65 ile kalibre, çizgi)
    plt.rcParams.update({"font.size": 16})
    fig, ax = plt.subplots(figsize=(11, 7))
    cols = {"X1X": ("tab:red", "X (dikey)"), "Z1X": ("tab:blue", "Z (yanal)")}
    rr = np.linspace(rpm.min(), rpm.max(), 200)
    for col, (c, name) in cols.items():
        ax.loglog(rpm, df[col].values, "o", color=c, ms=9, label="%s ölçülen" % name)
        ax.loglog(rr, fits[(col, 4)][0] * rr ** 4, "-", color=c, lw=2.5, label="%s  a·RPM⁴ modeli" % name)
    ax.set_xlim(rpm.min() * 0.97, rpm.max() * 1.03)
    xt = [5000, 6000, 7000, 8000]
    ax.set_xticks(xt)
    ax.set_xticklabels([str(v) for v in xt])
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax.grid(True, which="both", alpha=0.3)
    ax.set_xlabel("Devir (RPM)")
    ax.set_ylabel("1X genliği (mg)")
    ax.set_title("1X ivmesi ≈ RPM⁴ ile büyüyor")
    ax.legend(loc="lower right", fontsize=14)
    fig.tight_layout()
    p = os.path.join(OUT, "slide_rezonans.png")
    fig.savefig(p, dpi=130)
    print("\nyazildi:", os.path.abspath(p))


if __name__ == "__main__":
    main()
