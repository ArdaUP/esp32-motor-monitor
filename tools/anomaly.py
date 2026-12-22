"""Anomali tespiti: eğitim saglam_isk2, test saglam_isk3 ve dengesiz_isk.

Kullanım: tools/.venv/Scripts/python tools/anomaly.py
Çıktı: data/anomaly/
  results.csv  : test kademeleri, yöntem A (RPM ve duty eşleştirmeli) ve yöntem B skorları
  sigma.csv    : öznitelik başına gürültü ölçeği σ (dB, yalnız isk2'den)
  summary.csv  : yöntem/tarama başına anomali sayısı (x/N)
  score_A.png, score_B.png, score_A2.png
  slide_1x.png : sunum grafiği, X1X ve Z1X (mg) - duty, sağlam bandı (isk2+isk3 min–max)

Kurallar (önceden sabit, test verisine bakılarak ayarlanmadı):
  - Analiz aralığı duty %45–97.5 (her üç taramada).
  - Öznitelikler dB (20·log10 mg): rmsX/Y/Z, her eksende 1X/3X/6X. NaN olan öznitelik o kademede atlanır.
  - Yöntem A: test kademesi isk2'ye RPM ile eşlenir (isk2 dB öznitelikleri RPM'e göre doğrusal
    interpolasyon); isk2 RPM aralığı dışı = kapsam dışı. Duty eşleştirmeli sonuç da verilir.
    σ = 1.4826·MAD(isk2_dB − 5 noktalı kayan medyan), taban 1 dB. z = (test − isk2) / σ,
    skor = sqrt(ort z²), eşik 3.
  - Yöntem B: Isolation Forest (n_estimators=200, random_state=0), eğitim yalnız isk2
    (dB öznitelikleri 6X hariç + duty). Skor = −score_samples (büyük = anormal).
    Eşik = isk2 eğitim skorlarının en büyüğü; test skoru bundan büyükse anomali.

  - Yöntem A2 (7 Aralık, v1 = A ve B sonuçları GÖRÜLDÜKTEN SONRA tanımlandı): A ile aynı
    (RPM eşleştirme, σ yalnız isk2'den, 1 dB taban, sqrt(ort z²), eşik 3); tek fark öznitelikler:
    yalnız radyal 1X, X1X ve Z1X. Fiziksel gerekçe: dengesizlik 1X'te dönen radyal kuvvettir;
    X dikey ve Z yanal eksen radyal, Y eksenel. Test verisi görülerek seçildiği için A2 bağımsız
    bir doğrulama değildir; v1 A/B değiştirilmedi.
  - Tarama düzeyi karar (A, A2, B): değerlendirilen kademelerin %50'sinden fazlası anomali ise
    "ANORMAL", değilse "NORMAL". A ve A2'de değerlendirilen = RPM kapsamı içindeki kademeler,
    B'de skoru hesaplanabilen kademeler.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from sklearn.ensemble import IsolationForest

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "data" / "anomaly"
TRAIN = ("isk2", "saglam_isk2_20261207_150350")
TESTS = {
    "isk3": "saglam_isk3_20261207_152015",
    "dengesiz": "dengesiz_isk_20261207_151143",
}
STYLE = {
    "isk3": dict(color="#00b894", marker="^", label="saglam_isk3 (pervane A, yeniden takılı)"),
    "dengesiz": dict(color="#f47230", marker="s", label="dengesiz_isk (pervane B, silikon)"),
}
DUTY_MIN, DUTY_MAX = 45.0, 97.5
FEATS = [f"rms{a}" for a in "XYZ"] + [f"{a}{o}" for a in "XYZ" for o in ("1X", "3X", "6X")]
FEATS_B = [f for f in FEATS if not f.endswith("6X")]
FEATS_A2 = ["X1X", "Z1X"]  # v1 sonrası, fiziksel gerekçeyle (radyal 1X)
SIGMA_FLOOR = 1.0
Z_THRESH = 3.0
EPS = 1e-6


def load(folder):
    df = pd.read_csv(ROOT / "data" / folder / "steps.csv")
    df = df[(df.duty >= DUTY_MIN - EPS) & (df.duty <= DUTY_MAX + EPS)].reset_index(drop=True)
    for f in FEATS:
        v = df[f].to_numpy(float)
        with np.errstate(divide="ignore", invalid="ignore"):
            df[f + "_db"] = np.where(v > 0, 20 * np.log10(v), np.nan)
    return df


def robust_sigma(train):
    """Öznitelik başına σ: dB eğrisi ile 5 noktalı kayan medyanın farkı, 1.4826·MAD."""
    rows = {}
    t = train.sort_values("duty")
    for f in FEATS:
        y = t[f + "_db"]
        med = y.rolling(5, center=True, min_periods=3).median()
        r = (y - med).dropna().to_numpy()
        mad = np.median(np.abs(r - np.median(r)))
        s_raw = 1.4826 * mad
        rows[f] = dict(sigma_raw_db=s_raw, sigma_db=max(s_raw, SIGMA_FLOOR), n=len(r))
    return pd.DataFrame(rows).T


def ref_by_rpm(train, rpm):
    """isk2 dB özniteliklerinin RPM'e göre doğrusal interpolasyonu. Aralık dışı → NaN."""
    t = train.sort_values("rpm_mean")
    assert np.all(np.diff(t.rpm_mean) > 0), "isk2 RPM'i monoton artan değil"
    out = {}
    for f in FEATS:
        y = t[f + "_db"].to_numpy()
        x = t.rpm_mean.to_numpy()
        ok = np.isfinite(y)
        out[f] = np.interp(rpm, x[ok], y[ok], left=np.nan, right=np.nan)
    return out


def score_a(test_row, ref, sigma, feats=FEATS):
    z = {}
    for f in feats:
        tv, rv = test_row[f + "_db"], ref[f]
        if np.isfinite(tv) and np.isfinite(rv):
            z[f] = (tv - rv) / sigma.loc[f, "sigma_db"]
    if not z:
        return np.nan, {}
    return float(np.sqrt(np.mean(np.square(list(z.values()))))), z


def top3(z):
    items = sorted(z.items(), key=lambda kv: -abs(kv[1]))[:3]
    return "; ".join(f"{k} {v:+.1f}" for k, v in items)


def karar(flags):
    """Tarama düzeyi: değerlendirilen kademelerin %50'sinden fazlası anomali → ANORMAL."""
    flags = pd.Series(flags).astype(bool)
    return "ANORMAL" if len(flags) and flags.sum() > 0.5 * len(flags) else "NORMAL"


def plot_score_a2(res, tests):
    fig, ax = plt.subplots(figsize=(9, 4.8))
    for name in tests:
        g = res[(res.tarama == name) & (res.kapsam == "ic")]
        st = STYLE[name]
        ax.plot(g.duty, g.skorA2, color=st["color"], marker=st["marker"], ls="-", label=st["label"])
    ax.axhline(Z_THRESH, color="k", lw=1, ls="--", label=f"eşik {Z_THRESH:g}")
    ax.set_yscale("log")
    ax.set_xlabel("duty (%)")
    ax.set_ylabel("skor A2 = √ort(z²), X1X+Z1X")
    ax.set_title("Yöntem A2 (radyal 1X, v1 sonrası tanımlandı), RPM eşl.; kapsam dışı çizilmedi",
                 fontsize=10)
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "score_A2.png", dpi=130)
    plt.close(fig)


def plot_slide(train, tests):
    """Sunum grafiği: X1X ve Z1X (mg) - duty, sağlam bandı = isk2 ve isk3 min–max."""
    isk2 = train.set_index("duty")
    isk3 = tests["isk3"].set_index("duty")
    dng = tests["dengesiz"].set_index("duty")
    plt.rcParams.update({"font.size": 16})
    fig, axes = plt.subplots(1, 2, figsize=(16, 7), sharey=True)
    for ax, f, ttl in zip(axes, ["X1X", "Z1X"], ["X ekseni (dikey) – 1X", "Z ekseni (yanal) – 1X"]):
        lo = np.minimum(isk2[f], isk3[f])
        hi = np.maximum(isk2[f], isk3[f])
        ax.fill_between(isk2.index, lo, hi, color="#00b894", alpha=0.25, label="sağlam bandı (min–maks)")
        ax.plot(isk2.index, isk2[f], color="#257de0", marker="o", lw=2, label="sağlam, 1. tarama")
        ax.plot(isk3.index, isk3[f], color="#00b894", marker="^", lw=2,
                label="sağlam, pervane söküp takıldı")
        ax.plot(dng.index, dng[f], color="#f47230", marker="s", lw=2.5,
                label="dengesiz (kanatta silikon)")
        ax.set_yscale("log")
        ax.set_title(ttl)
        ax.set_xlabel("PWM görev oranı (%)")
        ax.grid(True, which="both", alpha=0.3)
    axes[0].set_ylabel("1X titreşim genliği (mg)")
    axes[0].legend(fontsize=13, loc="lower right")
    # oran: dengesiz / sağlam bandının üstü, aynı duty (RPM dengesizde ~%5 yüksek)
    r = pd.concat([dng[f] / np.maximum(isk2[f], isk3[f]) for f in ("X1X", "Z1X")])
    fig.suptitle(f"Dengesiz pervanede 1X genliği sağlam bandının üstünün {r.min():.0f}–{r.max():.0f} katı "
                 f"(medyan {r.median():.0f}×, aynı duty)", fontsize=20)
    fig.tight_layout()
    fig.savefig(OUT / "slide_1x.png", dpi=150)
    plt.close(fig)
    plt.rcParams.update(plt.rcParamsDefault)


def main():
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    OUT.mkdir(parents=True, exist_ok=True)
    train = load(TRAIN[1])
    tests = {k: load(v) for k, v in TESTS.items()}
    rpm_lo, rpm_hi = train.rpm_mean.min(), train.rpm_mean.max()

    sigma = robust_sigma(train)
    sigma.round(2).to_csv(OUT / "sigma.csv", index_label="oznitelik")

    # Yöntem B: Isolation Forest, eğitim yalnız isk2
    cols_b = [f + "_db" for f in FEATS_B] + ["duty"]
    assert train[cols_b].notna().all().all(), "isk2'de B özniteliklerinde NaN var"
    iso = IsolationForest(n_estimators=200, random_state=0).fit(train[cols_b].to_numpy())
    train_b = -iso.score_samples(train[cols_b].to_numpy())
    thr_b = float(train_b.max())

    train_ref_duty = train.set_index("duty")
    rows = []
    for name, df in tests.items():
        refs = ref_by_rpm(train, df.rpm_mean.to_numpy())
        xb = df[cols_b].to_numpy()
        okb = np.isfinite(xb).all(axis=1)
        sb = np.full(len(df), np.nan)
        sb[okb] = -iso.score_samples(xb[okb])
        for i, r in df.iterrows():
            in_scope = rpm_lo <= r.rpm_mean <= rpm_hi
            ref_r = {f: refs[f][i] for f in FEATS}
            sA, zA = score_a(r, ref_r, sigma) if in_scope else (np.nan, {})
            sA2, zA2 = score_a(r, ref_r, sigma, FEATS_A2) if in_scope else (np.nan, {})
            # duty eşleştirmeli
            tr = train_ref_duty.loc[r.duty]
            ref_d = {f: tr[f + "_db"] for f in FEATS}
            sD, zD = score_a(r, ref_d, sigma)
            rows.append(dict(
                tarama=name, duty=r.duty, rpm=round(r.rpm_mean, 1),
                kapsam="ic" if in_scope else "kapsam disi",
                skorA=sA, anomaliA=(bool(sA > Z_THRESH) if in_scope else None), nfeatA=len(zA),
                top3_zA=top3(zA),
                skorA_duty=sD, anomaliA_duty=bool(sD > Z_THRESH), top3_zA_duty=top3(zD),
                skorB=sb[i], anomaliB=(bool(sb[i] > thr_b) if np.isfinite(sb[i]) else None),
                skorA2=sA2, anomaliA2=(bool(sA2 > Z_THRESH) if in_scope else None),
                zA2=top3(zA2),
            ))
    res = pd.DataFrame(rows)
    res.round(3).to_csv(OUT / "results.csv", index=False)

    # Özet
    summ = []
    for name in tests:
        g = res[res.tarama == name]
        gi = g[g.kapsam == "ic"]
        summ.append(dict(
            tarama=name,
            A_rpm=f"{int(gi.anomaliA.sum())}/{len(gi)}",
            A_rpm_kapsam_disi=int((g.kapsam != "ic").sum()),
            A_duty=f"{int(g.anomaliA_duty.sum())}/{len(g)}",
            B=f"{int(g.anomaliB.fillna(False).sum())}/{int(g.anomaliB.notna().sum())}",
            A2_rpm=f"{int(gi.anomaliA2.sum())}/{len(gi)}",
            karar_A=karar(gi.anomaliA),
            karar_A2=karar(gi.anomaliA2),
            karar_B=karar(g.anomaliB.dropna()),
        ))
    summ = pd.DataFrame(summ)
    summ.to_csv(OUT / "summary.csv", index=False)
    plot_score_a2(res, tests)
    plot_slide(train, tests)

    # Grafikler
    fig, ax = plt.subplots(figsize=(9, 4.8))
    for name in tests:
        g = res[res.tarama == name]
        st = STYLE[name]
        gi = g[g.kapsam == "ic"]
        ax.plot(gi.duty, gi.skorA, color=st["color"], marker=st["marker"], ls="-",
                label=st["label"] + " — RPM eşl.")
        ax.plot(g.duty, g.skorA_duty, color=st["color"], marker=st["marker"], ls=":",
                mfc="none", alpha=0.7, label=st["label"] + " — duty eşl.")
    ax.axhline(Z_THRESH, color="k", lw=1, ls="--", label=f"eşik {Z_THRESH:g}")
    ax.set_yscale("log")
    ax.set_xlabel("duty (%)")
    ax.set_ylabel("skor A = √ort(z²)")
    ax.set_title("Yöntem A (z-skor), referans saglam_isk2; RPM eşl. kapsam dışı kademeler çizilmedi")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "score_A.png", dpi=130)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.8))
    ax.plot(train.duty, train_b, color="#888888", marker="o", ls="-", lw=1,
            label="saglam_isk2 (eğitim)")
    for name in tests:
        g = res[res.tarama == name]
        st = STYLE[name]
        ax.plot(g.duty, g.skorB, color=st["color"], marker=st["marker"], ls="-", label=st["label"])
    ax.axhline(thr_b, color="k", lw=1, ls="--", label=f"eşik = eğitim maks. {thr_b:.3f}")
    ax.set_yscale("log")
    ax.set_xlabel("duty (%)")
    ax.set_ylabel("skor B = −score_samples")
    ax.set_title("Yöntem B (Isolation Forest, eğitim 22 kademe saglam_isk2)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "score_B.png", dpi=130)
    plt.close(fig)

    pd.set_option("display.width", 200)
    print(f"Eğitim: isk2, {len(train)} kademe, RPM {rpm_lo:.0f}–{rpm_hi:.0f}")
    print("\nσ (dB):")
    print(sigma.round(2).to_string())
    print(f"\nYöntem B eşiği: {thr_b:.4f}")
    print("\nÖzet:")
    print(summ.to_string(index=False))
    print("\nSonuçlar:")
    print(res.drop(columns=["nfeatA"]).round(2).to_string(index=False))
    print(f"\nÇıktı: {OUT}")


if __name__ == "__main__":
    main()
