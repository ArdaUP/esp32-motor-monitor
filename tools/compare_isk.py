"""saglam_isk2 / saglam_isk3 / dengesiz_isk karşılaştırması (duty %45–100).

Kullanım: tools/.venv/Scripts/python tools/compare_isk.py
Çıktı: data/compare_isk/
  table_<oznitelik>.csv : duty bazında üç taramanın değerleri (rms, 1X/3X/6X)
  diff_db.csv           : öznitelik başına |isk2-isk3| ve |isk2-dengesiz| (dB, medyan/maks)
  amp_1x.png            : 1X genliği - duty (eksen başına panel, üç tarama)
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
RUNS = {  # sıra = renk sırası (sabit)
    "isk2": "saglam_isk2_20261207_150350",
    "dengesiz": "dengesiz_isk_20261207_151143",
    "isk3": "saglam_isk3_20261207_152015",
}
STYLE = {
    "isk2": dict(color="#257de0", marker="o", ls="-", label="saglam_isk2 (pervane A)"),
    "dengesiz": dict(color="#f47230", marker="s", ls="--", label="dengesiz_isk (pervane B, silikon)"),
    "isk3": dict(color="#00b894", marker="^", ls=":", label="saglam_isk3 (pervane A, yeniden takılı)"),
}
FEATS = [f"rms{a}" for a in "XYZ"] + [f"{a}{o}" for a in "XYZ" for o in ("1X", "3X", "6X")]
OUT = ROOT / "data" / "compare_isk"


def db(a, b):
    return np.abs(20 * np.log10(a / b))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    d = {}
    for k, folder in RUNS.items():
        df = pd.read_csv(ROOT / "data" / folder / "steps.csv")
        df = df[df.duty >= 45 - 1e-6].set_index("duty")
        d[k] = df
    duty = d["isk2"].index
    for k in d:
        assert (d[k].index == duty).all(), "duty kademeleri eslesmiyor"

    # duty bazında tablolar
    rpm = pd.DataFrame({k: d[k].rpm_mean for k in d}).round(0)
    rpm.to_csv(OUT / "table_rpm.csv")
    for f in FEATS:
        pd.DataFrame({k: d[k][f] for k in d}).round(1).to_csv(OUT / f"table_{f}.csv")

    # fark karşılaştırması (dB), duty eşleştirmeli
    rows = []
    for f in FEATS:
        a, b, c = d["isk2"][f], d["isk3"][f], d["dengesiz"][f]
        rep, unb = db(a, b), db(a, c)
        rows.append(dict(oznitelik=f, rep_med_db=rep.median(), rep_max_db=rep.max(),
                         dng_med_db=unb.median(), dng_max_db=unb.max(),
                         oran_med=unb.median() / rep.median(),
                         dng_buyuk_kademe=int((unb > rep).sum()), n=len(rep)))
    diff = pd.DataFrame(rows).set_index("oznitelik").round(2)
    diff.to_csv(OUT / "diff_db.csv")

    # RPM eşleştirmeli kontrol: isk3 ve dengesiz isk2'nin RPM'lerine log-interpolasyon
    lo = max(d[k].rpm_mean.min() for k in d)
    hi = min(d[k].rpm_mean.max() for k in d)
    r0 = d["isk2"].rpm_mean
    m = (r0 >= lo) & (r0 <= hi)
    rows = []
    for f in FEATS:
        a = d["isk2"][f][m].values
        def li(k):  # NaN (Nyquist ustu) kademeleri atlanarak log-interpolasyon
            s = d[k][f].dropna()
            v = np.exp(np.interp(r0[m], d[k].rpm_mean[s.index], np.log(s)))
            v[r0[m].values > d[k].rpm_mean[s.index].max()] = np.nan
            return v
        rows.append(dict(oznitelik=f, rep_med_db=np.nanmedian(db(a, li("isk3"))),
                         dng_med_db=np.nanmedian(db(a, li("dengesiz")))))
    diff_rpm = pd.DataFrame(rows).set_index("oznitelik").round(2)
    diff_rpm.to_csv(OUT / "diff_db_rpm.csv")

    pd.set_option("display.width", 200)
    print("RPM:\n", rpm.astype(int).to_string(), "\n")
    for g in (["rmsX", "rmsY", "rmsZ"], ["X1X", "Y1X", "Z1X"], ["X3X", "Y3X", "Z3X"], ["X6X", "Y6X", "Z6X"]):
        t = pd.concat({f: pd.DataFrame({k: d[k][f] for k in d}) for f in g}, axis=1).round(0).astype("Int64")
        print(t.to_string(), "\n")
    print("Duty eslestirmeli fark (dB):\n", diff.to_string(), "\n")
    print(f"RPM eslestirmeli fark (dB, {lo:.0f}-{hi:.0f} RPM, {m.sum()} kademe):\n", diff_rpm.to_string())

    # 1X grafiği
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.6), sharex=True, sharey=True)
    for ax, axis in zip(axs, "XYZ"):
        for k in RUNS:
            st = STYLE[k]
            ax.plot(duty, d[k][f"{axis}1X"], color=st["color"], ls=st["ls"], marker=st["marker"],
                    ms=5, lw=2, label=st["label"])
        ax.set_yscale("log")
        ax.set_title(f"{axis} ekseni 1X", fontsize=11)
        ax.set_xlabel("duty (%)")
        ax.grid(True, which="major", color="#e4e4e4", lw=0.8)
        ax.grid(True, which="minor", color="#f2f2f2", lw=0.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axs[0].set_ylabel("1X genliği (mg, log)")
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, fontsize=10, frameon=False, loc="lower center", ncol=3)
    fig.suptitle("1X genliği - duty (işkenceyle sıkıştırılmış düzenek, 7 Aralık; X dikey, Y eksenel, Z yanal)",
                 fontsize=12)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(OUT / "amp_1x.png", dpi=130)
    print("\nPNG:", OUT / "amp_1x.png")


if __name__ == "__main__":
    main()
