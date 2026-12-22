"""Tarama grafikleri.

Kullanım: tools/.venv/Scripts/python tools/plot_sweep.py data/<klasör>

Klasöre kaydeder:
  rpm_rms.png      (a) RPM - RMS (X, Y, Z)
  waterfall.png    (b) RPM - frekans ısı haritası, 1X/3X/6X mertebe çizgileri. Üst: dB re 1 mg;
                   alt: her kademe kendi medyanına göre (geniş bant seviyesi çıkarılmış)
  orders.png       (c) 1X / 3X / 6X genliklerinin RPM ile değişimi
Konsola: RPM aralığı, en yüksek RMS kademesi ve sabit frekanslı (yatay) bant adayları
(her frekans bininin kademeler üzerindeki medyanı: hıza göre kayan mertebe çizgileri
medyanda bastırılır, hızdan bağımsız rezonanslar kalır).
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.signal import find_peaks

AXES = "XYZ"
AX_COLOR = {"X": "#257de0", "Y": "#f47230", "Z": "#00b894"}   # sabit sıra: X, Y, Z
AX_NAME = {"X": "X (dikey)", "Y": "Y (eksenel)", "Z": "Z (yanal)"}
ORDERS = (1, 3, 6)
MIN_BIN = 3            # DC ve Hann ana lobu kalıntısı
TEXT2 = "#666666"

plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 150, "font.size": 9,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
    "axes.edgecolor": "#999999", "axes.labelcolor": "#191919",
    "xtick.color": TEXT2, "ytick.color": TEXT2, "lines.linewidth": 2,
})


def load(folder: Path):
    df = pd.read_csv(folder / "steps.csv")
    z = np.load(folder / "spectra.npz")
    return df, z["spec"], z["freqs"], str(z["label"])


def plot_rms(df, folder, label):
    fig, ax = plt.subplots(figsize=(7, 4))
    for a in AXES:
        ax.plot(df["rpm_mean"], df[f"rms{a}"], "-o", ms=4, color=AX_COLOR[a], label=AX_NAME[a])
    ax.set_xlabel("RPM")
    ax.set_ylabel("RMS ivme (mg)")
    ax.set_title(f"RPM - titreşim RMS ({label})", loc="left")
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(folder / "rpm_rms.png")
    plt.close(fig)


def edges_from_centers(c):
    c = np.asarray(c, float)
    if len(c) == 1:
        return np.array([c[0] - 10, c[0] + 10])
    mid = (c[1:] + c[:-1]) / 2
    e = np.concatenate([[c[0] - (mid[0] - c[0])], mid, [c[-1] + (c[-1] - mid[-1])]])
    return np.maximum.accumulate(e + np.arange(len(e)) * 1e-3)   # tekrar eden RPM'de sıfır genişlik olmasın


def plot_waterfall(df, spec, freqs, folder, label):
    order = np.argsort(df["rpm_mean"].to_numpy(), kind="stable")
    rpm = df["rpm_mean"].to_numpy()[order]
    dfh = float(np.nanmedian(df["df"]))
    f = np.arange(spec.shape[2]) * dfh
    xe = edges_from_centers(rpm)
    ye = np.concatenate([f - dfh / 2, [f[-1] + dfh / 2]])

    db = 20 * np.log10(np.maximum(spec[order], 0.05))          # dB re 1 mg
    db[:, :, :MIN_BIN] = np.nan
    vmax = np.nanpercentile(db, 99.7)
    vmin = vmax - 45

    # Alt satır: her kademe kendi medyan seviyesine göre (dB). Kademeden kademeye
    # değişen geniş bant seviyesi (dikey şeritler) çıkarılır; hızdan bağımsız
    # rezonanslar yatay bant, mertebeler eğik çizgi olarak kalır.
    dbn = db - np.nanmedian(db, axis=2, keepdims=True)

    fig, axs = plt.subplots(2, 3, figsize=(15, 10.5), sharex=True, sharey=True,
                            constrained_layout=True)
    rows = [(db, vmin, vmax, "Genlik (dB re 1 mg)", ""),
            (dbn, -6, 24, "Kademe medyanına göre (dB)", ", kademe normalize")]
    for row, (data, lo, hi, cblabel, suffix) in enumerate(rows):
        for i, a in enumerate(AXES):
            ax = axs[row, i]
            m = ax.pcolormesh(xe, ye, data[:, i, :].T, cmap="magma", vmin=lo, vmax=hi,
                              shading="flat", rasterized=True)
            r = np.linspace(xe[0], xe[-1], 50)
            for k in ORDERS:
                ax.plot(r, k * r / 60, "--", color="white", lw=0.8, alpha=0.55)
                fx = xe[-1]
                fy = k * fx / 60
                if fy < 0.95 * f[-1]:
                    ax.text(fx, fy, f" {k}X", color="white", va="center", ha="right", fontsize=8,
                            fontweight="bold")
                else:   # üstten çıkıyorsa üst kenarda etiketle
                    ax.text(f[-1] * 60 / k, f[-1], f"{k}X ", color="white", va="top", ha="right",
                            fontsize=8, fontweight="bold")
            ax.set_xlim(xe[0], xe[-1])
            ax.set_ylim(0, f[-1])
            ax.grid(False)
            ax.set_title(AX_NAME[a] + suffix, loc="left")
            if row == 1:
                ax.set_xlabel("RPM")
        axs[row, 0].set_ylabel("Frekans (Hz)")
        cb = fig.colorbar(m, ax=axs[row, :], shrink=0.9, pad=0.01)
        cb.set_label(cblabel)
    fig.suptitle(f"RPM - frekans haritası ({label}); kesikli: 1X, 3X, 6X", x=0.01, ha="left")
    fig.savefig(folder / "waterfall.png")
    plt.close(fig)
    return f, db


def plot_orders(df, folder, label):
    fig, axs = plt.subplots(1, 3, figsize=(13, 4), sharex=True, constrained_layout=True)
    for i, k in enumerate(ORDERS):
        ax = axs[i]
        for a in AXES:
            ax.plot(df["rpm_mean"], df[f"{a}{k}X"], "-o", ms=3.5, color=AX_COLOR[a], label=AX_NAME[a])
        ax.set_title(f"{k}X", loc="left")
        ax.set_xlabel("RPM")
    axs[0].set_ylabel("Genlik (mg)")
    axs[0].legend(frameon=False)
    fig.suptitle(f"Mertebe genlikleri ({label})", x=0.01, ha="left")
    fig.savefig(folder / "orders.png")
    plt.close(fig)


def horizontal_bands(f, db, n=6):
    """Her eksen için kademeler üzerinden medyan spektrumdaki belirgin tepeler."""
    res = {}
    for i, a in enumerate(AXES):
        med = np.nanmedian(db[:, i, MIN_BIN:], axis=0)
        med = np.concatenate([np.full(MIN_BIN, med.min()), med])
        base = pd.Series(med).rolling(41, center=True, min_periods=1).median().to_numpy()
        pk, pr = find_peaks(med, prominence=4, distance=6)
        pk = pk[med[pk] - base[pk] >= 6]                   # yerel tabandan >= 6 dB
        pk = pk[np.argsort(-(med[pk] - base[pk]))][:n]
        res[a] = sorted((float(f[p]), float(med[p]), float(med[p] - base[p])) for p in pk)
    return res


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    folder = Path(sys.argv[1])
    df, spec, freqs, label = load(folder)
    dfs = df.sort_values("rpm_mean", kind="stable")
    plot_rms(dfs, folder, label)
    f, db = plot_waterfall(df, spec, freqs, folder, label)
    plot_orders(dfs, folder, label)

    print(f"Etiket: {label}, {len(df)} kademe, duty {df['duty'].min():.1f}-{df['duty'].max():.1f} %")
    print(f"RPM araligi: {df['rpm_mean'].min():.0f} - {df['rpm_mean'].max():.0f} "
          f"(kademe ici std maks. {df['rpm_std'].max():.0f})")
    for a in AXES:
        r = df.loc[df[f"rms{a}"].idxmax()]
        print(f"  En yuksek RMS {a}: {r[f'rms{a}']:.1f} mg @ {r['rpm_mean']:.0f} RPM (duty {r['duty']:.1f} %)")
    tot = np.sqrt(df["rmsX"] ** 2 + df["rmsY"] ** 2 + df["rmsZ"] ** 2)
    r = df.loc[tot.idxmax()]
    print(f"  Toplam RMS maks.: {tot.max():.1f} mg @ {r['rpm_mean']:.0f} RPM")
    print("Yatay bant adaylari (medyan spektrum tepesi: frekans Hz, seviye dB, yerel tabandan fark dB):")
    for a, lst in horizontal_bands(f, db).items():
        print(f"  {a}: " + ", ".join(f"{fr:.1f} Hz ({lv:.0f} dB, +{pr:.0f})" for fr, lv, pr in lst))
    print(f"PNG: {folder / 'rpm_rms.png'}, {folder / 'waterfall.png'}, {folder / 'orders.png'}")


if __name__ == "__main__":
    main()
