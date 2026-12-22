"""Sağlam referans tablosu -> main/ref_table.h   (KALİBRASYON)

Tablo motora, pervaneye ve montaja özeldir: kendi düzeneğinizde önce
tools/sweep_logger.py ile sağlam taramalar alıp bu betiği çalıştırın.

Kullanım:
    python tools/gen_ref.py --healthy saglam_1 saglam_2 [--faulty dengesiz_1]
    python tools/gen_ref.py                  (depodaki örnek taramalar)

--healthy : sağlam taramaların etiketleri ya da klasör adları (en az 1; 2 önerilir,
            arada pervaneyi söküp takın ki montaj farkı da tabloya girsin).
--faulty  : varsa bilinen arızalı tarama. Sağlam zarfa girmez; duty -> RPM aralığına
            katılır ve kontrol raporunda kaç kademesinin eşiği geçtiği yazılır.

Üst zarf: sağlam taramaların tüm RPM noktalarının birleşimi ızgara olur; her ızgara
noktasında her tarama kendi RPM aralığı içindeyse doğrusal interpolasyonla
değerlendirilir, mevcut olanların maksimumu alınır. Firmware ızgara noktaları
arasında doğrusal interpolasyon yapar; aralık dışında karar vermez.

Ek olarak duty -> RPM makullük tablosu (tools/rpm_check.py ile aynı): verilen tüm
taramalar; her duty'de alt = 0.8 × min, üst = 1.2 × maks, beklenen = ortalama.

Kontrol çıktısı (sadece bilgi): her taramanın kademe oranları, ayrıca birini dışarıda
bırakma (referans tek sağlam taramadan, test diğerlerinden).
"""
import argparse
import os

import numpy as np
import pandas as pd

import rpm_check

ROOT = os.path.join(os.path.dirname(__file__), "..")
DATA = os.path.join(ROOT, "data")
OUT = os.path.join(ROOT, "main", "ref_table.h")
REF_RUNS = ["saglam_isk2", "saglam_isk3"]
FAULTY_RUNS = ["dengesiz_isk"]
THRESH = 8.0


def load(label):
    path = rpm_check.run_dir(label)
    d = pd.read_csv(os.path.join(path, "steps.csv"))
    bad = ~(d["rpm_mean"] > 0) | d["X1X"].isna() | d["Z1X"].isna()
    if bad.any():
        print("UYARI %s: motorun donmedigi ya da 1X okunamayan kademeler atlandi: duty %s"
              % (label, ", ".join("%g" % x for x in d.loc[bad, "duty"])))
        d = d[~bad]
    if len(d) < 2:
        raise SystemExit("%s: gecerli kademe yok (RPM sensorunu kontrol edin)" % label)
    d = d.sort_values("rpm_mean")
    return os.path.basename(path), d


def envelope(runs):
    grid = np.unique(np.concatenate([r["rpm_mean"].values for r in runs]))
    out = {}
    for col in ("X1X", "Z1X"):
        vals = np.full(grid.shape, -np.inf)
        for r in runs:
            x = r["rpm_mean"].values
            y = r[col].values
            inside = (grid >= x.min()) & (grid <= x.max())
            vals[inside] = np.maximum(vals[inside], np.interp(grid[inside], x, y))
        out[col] = vals
    return grid, out


def ratio(df, grid, env):
    rpm = df["rpm_mean"].values
    inside = (rpm >= grid[0]) & (rpm <= grid[-1])
    rx = df["X1X"].values / np.interp(rpm, grid, env["X1X"])
    rz = df["Z1X"].values / np.interp(rpm, grid, env["Z1X"])
    r = np.maximum(rx, rz)
    r[~inside] = np.nan
    return r


def report(title, grid, env, tests):
    print("\n== %s (ref aralik %.0f-%.0f RPM, esik %.1f) ==" % (title, grid[0], grid[-1], THRESH))
    for name, df in tests:
        r = ratio(df, grid, env)
        ok = ~np.isnan(r)
        n_alarm = int(np.sum(r[ok] > THRESH))
        print("%-14s kademe %2d, aralikta %2d, oran>%.0f: %2d | oran min/medyan/maks %.2f / %.2f / %.2f"
              % (name, len(df), ok.sum(), THRESH, n_alarm,
                 np.nanmin(r), np.nanmedian(r), np.nanmax(r)))
        print("   " + " ".join("%.0f:%s" % (rpm, "-" if np.isnan(v) else "%.1f" % v)
                               for rpm, v in zip(df["rpm_mean"].values, r)))


def main():
    ap = argparse.ArgumentParser(description="Saglam taramalardan main/ref_table.h uretir (kalibrasyon)")
    ap.add_argument("--healthy", nargs="+", metavar="TARAMA", help="saglam tarama(lar)")
    ap.add_argument("--faulty", nargs="+", metavar="TARAMA", help="bilinen arizali tarama(lar), istege bagli")
    a = ap.parse_args()
    if a.faulty and not a.healthy:
        ap.error("--faulty tek basina kullanilamaz, --healthy de verin")
    healthy = a.healthy or REF_RUNS
    faulty = (a.faulty or []) if a.healthy else FAULTY_RUNS
    runs = healthy + faulty

    loaded = {lab: load(lab) for lab in runs}
    ref_runs = [loaded[l][1] for l in healthy]
    grid, env = envelope(ref_runs)

    lines = [
        "/* Otomatik üretildi: tools/gen_ref.py. Elle düzenlemeyin. */",
        "/* Kaynak: %s */" % ", ".join(loaded[l][0] for l in healthy),
        "/* Sağlam 1X üst zarfı (%s taramanın her RPM noktasındaki maksimumu), mg, 3 blok güç ort. */" % ("iki" if len(healthy) == 2 else len(healthy)),
        "#pragma once",
        "",
        "#define REF_N %d" % len(grid),
        "#define REF_RPM_MIN %.1ff" % grid[0],
        "#define REF_RPM_MAX %.1ff" % grid[-1],
        "",
        "static const float ref_rpm[REF_N] = {",
    ]
    fmt = lambda a: ",\n".join("    " + ", ".join("%.2ff" % v for v in a[i:i + 8]) for i in range(0, len(a), 8))
    lines += [fmt(grid), "};", "", "static const float ref_x1x[REF_N] = {", fmt(env["X1X"]), "};", "",
              "static const float ref_z1x[REF_N] = {", fmt(env["Z1X"]), "};", ""]
    d, lo, hi, mid = rpm_check.duty_table(runs)
    lines += ["/* Duty -> RPM makullük aralığı (%s): alt = %.1f × min, üst = %.1f × maks, beklenen = ortalama */"
              % (", ".join(runs), rpm_check.LO_FRAC, rpm_check.HI_FRAC),
              "#define REF_DUTY_N %d" % len(d), "",
              "static const float ref_duty[REF_DUTY_N] = {", fmt(d), "};", "",
              "static const float ref_rpm_lo[REF_DUTY_N] = {", fmt(lo), "};", "",
              "static const float ref_rpm_hi[REF_DUTY_N] = {", fmt(hi), "};", "",
              "static const float ref_rpm_mid[REF_DUTY_N] = {", fmt(mid), "};", ""]
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print("yazildi:", os.path.abspath(OUT), "nokta:", len(grid))

    tests = [(l, loaded[l][1]) for l in runs]
    report("Zarf: " + " + ".join(healthy), grid, env, tests)
    if len(healthy) < 2:
        print("\nUYARI: tek saglam tarama. Sokup takma farki tabloda yok; ikinci bir tarama onerilir.")
        return
    # Birini dışarıda bırak: referans tek sağlam taramadan
    for ref in healthy:
        g, e = envelope([loaded[ref][1]])
        report("LOO: ref %s" % ref, g, e, [(l, loaded[l][1]) for l in runs if l != ref])


if __name__ == "__main__":
    main()
