"""RPM makullük kontrolü ve FFT yedek f_rot tahmini (firmware ui.c ile aynı algoritma).

1) Beklenen aralık: isk2/isk3/dengesiz_isk taramalarından duty -> RPM; her duty'de
   alt = 0.8 * min, üst = 1.2 * maks, beklenen = ortalama (duty'de doğrusal interpolasyon).
   TCRT RPM bu aralığın dışındaysa geçersiz.
2) FFT yedeği: P = X² + Z² (genlik², mg²). Beklenen f_rot'un ±%25 penceresinde P'nin
   en büyük bini 1X (pencere kenarındaysa reddedilir), parabolik interpolasyon.
   Doğrulama: 6·f ±%3 penceresindeki P maksimumu, 6·f ±%15 komşuluğunun (±%3 hariç)
   medyanının SIX_MIN_RATIO katından büyükse doğrulandı. 6·f·1.03 Nyquist üstündeyse
   doğrulanamaz.

Kullanım: tools/.venv/Scripts/python tools/rpm_check.py   (çevrimdışı test raporu)
"""
import glob
import os
import re
import sys

import numpy as np
import pandas as pd

ROOT = os.path.join(os.path.dirname(__file__), "..")
DATA = os.path.join(ROOT, "data")
RUNS = ["saglam_isk2", "saglam_isk3", "dengesiz_isk"]
LO_FRAC, HI_FRAC = 0.8, 1.2
WIN1 = 0.25
WIN6 = 0.03
NB6 = 0.15
SIX_MIN_RATIO = 4.0
MISMATCH = 0.10      # TCRT ile doğrulanmış FFT farkı
STRONG = 4.0         # FFT 1X (X veya Z) > STRONG × sağlam zarf


def run_dir(label):
    """Etiket (saglam_1) ya da tam klasör adı (saglam_1_20261207_150350) -> data/ altındaki klasör."""
    full = os.path.join(DATA, label)
    if os.path.isfile(os.path.join(full, "steps.csv")):
        return full
    d = sorted(x for x in glob.glob(os.path.join(DATA, label + "_*"))
               if re.fullmatch(re.escape(label) + r"_\d{8}_\d{6}", os.path.basename(x)))
    if len(d) != 1:
        raise SystemExit("'%s' icin data/ altinda tek klasor bekleniyordu, bulunan: %s\n"
                         "Birden fazlaysa tam klasor adini verin."
                         % (label, [os.path.basename(x) for x in d] or "yok"))
    return d[0]


def duty_table(runs=None):
    dfs = [pd.read_csv(os.path.join(run_dir(l), "steps.csv")).set_index("duty")["rpm_mean"]
           for l in (runs or RUNS)]
    t = pd.concat(dfs, axis=1).sort_index()
    t = t.where(t > 0).dropna(how="all")    # motorun dönmediği kademeler tabloya girmez
    return t.index.values, LO_FRAC * t.min(axis=1).values, HI_FRAC * t.max(axis=1).values, t.mean(axis=1).values


def expected(duty, tab):
    d, lo, hi, mid = tab
    if duty < d[0] or duty > d[-1]:
        return None
    return np.interp(duty, d, lo), np.interp(duty, d, hi), np.interp(duty, d, mid)


def fft_frot(x, z, df, f_exp):
    """x, z: genlik spektrumu (mg), bin 0..N. Dönüş (f_rot, doğrulandı, 6X oranı)."""
    p = x.astype(float) ** 2 + z.astype(float) ** 2
    n = len(p)
    i0 = max(3, int(np.ceil(f_exp * (1 - WIN1) / df)))
    i1 = min(n - 2, int(np.floor(f_exp * (1 + WIN1) / df)))
    if i1 <= i0 + 1:
        return None, False, 0.0
    i = i0 + int(np.argmax(p[i0:i1 + 1]))
    if i == i0 or i == i1:
        return None, False, 0.0
    a, b, c = np.sqrt(p[i - 1]), np.sqrt(p[i]), np.sqrt(p[i + 1])
    den = a - 2 * b + c
    delta = 0.5 * (a - c) / den if den != 0 else 0.0
    f = (i + delta) * df
    f6 = 6 * f
    j0, j1 = int(np.ceil(f6 * (1 - WIN6) / df)), int(np.floor(f6 * (1 + WIN6) / df))
    k0, k1 = int(np.ceil(f6 * (1 - NB6) / df)), int(np.floor(f6 * (1 + NB6) / df))
    if j1 >= n - 1:
        return f, False, 0.0
    k1 = min(k1, n - 1)
    pk = p[j0:j1 + 1].max()
    nb = np.concatenate([p[k0:j0], p[j1 + 1:k1 + 1]])
    r = pk / np.median(nb) if len(nb) else 0.0
    return f, r >= SIX_MIN_RATIO, r


def load_ref():
    import re
    t = open(os.path.join(ROOT, "main", "ref_table.h"), encoding="utf-8").read()
    arr = lambda n: np.array([float(x) for x in re.search(n + r"\[REF_N\] = \{(.*?)\};", t, re.S)
                              .group(1).replace("f", "").split(",")])
    return arr("ref_rpm"), arr("ref_x1x"), arr("ref_z1x")


def harm(m, df, f):
    c = int(round(f / df))
    return m[max(1, c - 2):c + 3].max()


def decide(duty, rpm_tcrt, x, z, df, tab, ref):
    """Firmware ui.c poll_fft ile aynı RPM kaynağı seçimi. Dönüş (kaynak, rpm, f_fft, ok, güç oranı)."""
    e = expected(duty, tab)
    if e is None:
        return "TCRT", rpm_tcrt, None, False, np.nan
    f, ok, _ = fft_frot(x, z, df, e[2] / 60)
    strong = np.nan
    if f and ok:
        r, rx, rz = ref
        rpm_f = f * 60
        if r[0] <= rpm_f <= r[-1]:
            strong = max(harm(x, df, f) / np.interp(rpm_f, r, rx), harm(z, df, f) / np.interp(rpm_f, r, rz))
    if not (e[0] <= rpm_tcrt <= e[1]):
        return ("FFT", f * 60, f, ok, strong) if ok else ("GEC", -1, f, ok, strong)
    if ok and strong > STRONG and abs(f * 60 / rpm_tcrt - 1) > MISMATCH:
        return "FFT*", f * 60, f, ok, strong
    return "TCRT", rpm_tcrt, f, ok, strong


def mismatch_test():
    tab, ref = duty_table(), load_ref()
    print("\n== Uyusmazlik kurali (dogrulanmis FFT, 1X > %.0f x zarf, fark > %%%.0f), 3 blok ort. spektrum ==" % (STRONG, MISMATCH * 100))
    for lab in RUNS:
        z = np.load(os.path.join(run_dir(lab), "spectra.npz"))
        n_ov = 0
        det = []
        strongs = []
        for k in range(len(z["duty"])):
            duty, rpm, df = float(z["duty"][k]), float(z["rpm"][k]), float(z["df"][k])
            src, use, f, ok, st = decide(duty, rpm, z["spec"][k, 0].astype(float), z["spec"][k, 2].astype(float), df, tab, ref)
            if ok and not np.isnan(st):
                strongs.append(st)
            if src != "TCRT":
                n_ov += 1
                det.append("%%%g %s TCRT %.0f -> %.0f (guc %.1f)" % (duty, src, rpm, use, st))
        print("%-13s TCRT ezilen %d/%d; dogrulanmis FFT'de 1X/zarf min %.1f medyan %.1f maks %.1f"
              % (lab, n_ov, len(z["duty"]), min(strongs), np.median(strongs), max(strongs)))
        for d in det:
            print("    " + d)


def main():
    tab = duty_table()
    print("Beklenen aralik (duty: alt-ust, beklenen):")
    print("  " + "  ".join("%g:%.0f-%.0f" % (d, lo, hi) for d, lo, hi in zip(tab[0], tab[1], tab[2])))

    print("\n== FFT tahmini, TCRT dogru taramalarda (3 blok ort. spektrum) ==")
    rows = []
    for lab in RUNS:
        z = np.load(os.path.join(run_dir(lab), "spectra.npz"))
        for k in range(len(z["duty"])):
            duty, rpm, df = float(z["duty"][k]), float(z["rpm"][k]), float(z["df"][k])
            e = expected(duty, tab)
            f, ok, r = fft_frot(z["spec"][k, 0], z["spec"][k, 2], df, e[2] / 60)
            err = (f * 60 / rpm - 1) * 100 if f else np.nan
            rows.append((lab, duty, rpm, f * 60 if f else np.nan, err, ok, r))
    t = pd.DataFrame(rows, columns=["run", "duty", "rpm_tcrt", "rpm_fft", "hata_%", "dogrulandi", "oran6x"])
    os.makedirs(os.path.join(DATA, "rpm_check"), exist_ok=True)
    t.to_csv(os.path.join(DATA, "rpm_check", "fft_vs_tcrt.csv"), index=False, float_format="%.2f")
    for lab, g in t.groupby("run", sort=False):
        okk = g[g.dogrulandi]
        print("%-13s dogrulanan %2d/%d, |hata| maks %.2f%% (dogrulananlarda), 6X oran min %.1f medyan %.1f"
              % (lab, len(okk), len(g), okk["hata_%"].abs().max() if len(okk) else np.nan, g.oran6x.min(), g.oran6x.median()))
        bad = g[~g.dogrulandi | (g["hata_%"].abs() > 3)]
        for _, x in bad.iterrows():
            print("    %%%-5g TCRT %5.0f FFT %5.0f (%+.1f%%) 6X oran %.1f %s" % (x.duty, x.rpm_tcrt, x.rpm_fft, x["hata_%"], x.oran6x, "dogrulandi" if x.dogrulandi else "DOGRULANAMADI"))

    print("\n== Kural 1 (duty araligi), kaydedilmis loglar ==")
    hdr = None
    for path in sorted(glob.glob(os.path.join(DATA, "ui_*", "log.txt"))):
        n = nb = 0
        bad = []
        for l in open(path, encoding="utf-8"):
            if "#STEP," in l:
                f = l.split("#STEP,")[1].split(",")
                duty, rpm = float(f[1]), float(f[2])
            elif "#UIB," in l:
                f = l.split("#UIB,")[1].split(",")
                duty, rpm = float(f[2]), float(f[3])
                if duty <= 0 or rpm <= 0:
                    continue
            else:
                continue
            e = expected(duty, tab)
            if e is None:
                continue
            n += 1
            if not (e[0] <= rpm <= e[1]):
                nb += 1
                bad.append("%g:%.0f" % (duty, rpm))
        if n:
            print("%-50s %3d olcum, aralik disi %3d  %s" % (os.path.relpath(path, DATA), n, nb,
                  " ".join(bad[:12]) + (" ..." if len(bad) > 12 else "")))


if __name__ == "__main__":
    main()
    mismatch_test()
