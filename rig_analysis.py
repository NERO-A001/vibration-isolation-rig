"""
Vibration-mount rig: analysis of the six sweep runs (11 Dec 2026).

For each run file it:
  1. reads the 12-byte frames after BEGIN
     (A5 5A | sensor | count hi, lo | X, Y, Z hi, lo | checksum)
     and tags every frame with the latest B count;
  2. cleans each sensor: marks readings at the +-2 g limit, converts to g,
     and replaces glitches (readings more than 0.4 g from the median of 5);
  3. cuts the run into speed steps (B count // 4000), skipping the first 1 s
     of each, and into 0.5 s chunks (B count // 250), then finds the spin
     frequency f0 from sensor A's spectrum;
  4. measures the vertical (Z) amplitude at f0 in every usable chunk for
     A and B, and gives B/A per step with an error bar.
Then it writes results.csv and draws transmissibility.png.

Run it from the folder that holds the .bin files:   python rig_analysis.py
Needs numpy, scipy and matplotlib:                  pip install numpy scipy matplotlib
"""

import csv

import numpy as np
from scipy.signal import medfilt
import matplotlib
matplotlib.use("Agg")            # draw straight to a file, no window
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, NullLocator, FuncFormatter


# ----------------------------------------------------------------- the runs
RUNS = [
    # file,                          mount,  run
    ("expA_2026-12-11_045708.bin", "tape", 1),
    ("expA_2026-12-11_050236.bin", "tape", 2),
    ("expA_2026-12-11_051000.bin", "tape", 3),
    ("expA_2026-12-11_054317.bin", "pads", 1),
    ("expA_2026-12-11_055752.bin", "pads", 2),
    ("expA_2026-12-11_060042.bin", "pads", 3),
]

# ----------------------------------------------------------------- settings
RATE = {0: 499.75, 1: 500.17}    # measured sample rate of each sensor (Hz); 0 = A, 1 = B
G_PER_COUNT = 1 / 16384          # +-2 g range
LIMIT = (32767, -32768)          # raw readings at the ends of the range
STEP_COUNTS = 4000               # the firmware changes speed every 4000 B counts (8 s)
SETTLE_COUNTS = 500              # skip the first 1 s of each step while the speed settles
CHUNK_COUNTS = 250               # 0.5 s chunks
N_STEPS = 12                     # steps 0-11 have the motor on
MIN_READINGS = 200               # a chunk needs this many readings from each sensor
MIN_CHUNKS = 7                   # a step needs at least 7 of its 14 chunks
GLITCH_G = 0.4                   # this far (g) from the median of 5 = a glitch
MAX_GLITCH_FRACTION = 0.02       # drop a chunk if over 2% of either sensor's Z readings were glitches
F0_RANGE = (15, 100)             # where to look for the spin frequency (Hz)
ZERO_PAD = 16                    # zero-padding factor for the f0 search

MOUNT_LABEL = {"tape": "Tape mount", "pads": "Foam pads"}
MOUNT_STYLE = {                  # colour + marker shape, so identity never rests on colour alone
    "tape": dict(color="#257de0", marker="o"),
    "pads": dict(color="#f47230", marker="s"),
}
TEXT, TEXT_2, RULE = "#191919", "#666666", "#9a9a9a"


# ------------------------------------------------------------ 1. read frames
def read_run(filename):
    """Return A's rows, B's rows (each row: B-count tag, raw X, raw Y, raw Z)
    and the number of error frames."""
    with open(filename, "rb") as f:
        data = f.read()

    i = data.find(b"BEGIN")
    if i < 0:
        raise ValueError(f"{filename}: no BEGIN line")

    rows = {0: [], 1: []}
    errors = 0
    b_count = 0
    while len(data) - i >= 12:                       # a whole frame still fits
        if (data[i] == 0xA5 and data[i + 1] == 0x5A
                and data[i + 2] in (0, 1, 2)
                and sum(data[i + 2:i + 11]) % 256 == data[i + 11]):
            sensor = data[i + 2]
            if sensor == 2:                          # error frame: count it, store nothing
                errors += 1
            else:
                if sensor == 1:                      # B's count is the clock for everything
                    b_count = data[i + 3] * 256 + data[i + 4]
                x = int.from_bytes(data[i + 5:i + 7], "big", signed=True)
                y = int.from_bytes(data[i + 7:i + 9], "big", signed=True)
                z = int.from_bytes(data[i + 9:i + 11], "big", signed=True)
                rows[sensor].append((b_count, x, y, z))
            i += 12
        else:
            i += 1                                   # not a frame here: step one byte and look again

    return np.array(rows[0]), np.array(rows[1]), errors


# ------------------------------------------------------------ 2. clean
def clean_sensor(table):
    """Return (tags, xyz in g with glitches fixed, at-limit flag per row,
    Z-glitch flag per row)."""
    tags = table[:, 0]
    raw = table[:, 1:4]
    at_limit = np.any((raw == LIMIT[0]) | (raw == LIMIT[1]), axis=1)

    xyz = raw * G_PER_COUNT
    z_glitch = None
    for k in range(3):
        x = xyz[:, k]
        middle = medfilt(x, 5)                       # median of each reading and 2 neighbours each side
        glitch = np.abs(x - middle) > GLITCH_G
        fixed = x.copy()
        fixed[glitch] = middle[glitch]
        xyz[:, k] = fixed
        if k == 2:
            z_glitch = glitch
    return tags, xyz, at_limit, z_glitch


# ------------------------------------------------------------ 3. spin frequency
def amplitude_spectrum(x, rate):
    """Hann-windowed, zero-padded FFT. Returns (frequencies in Hz, amplitudes in g)."""
    x = x - x.mean()
    w = np.hanning(len(x))
    n = len(x) * ZERO_PAD
    spectrum = np.fft.rfft(x * w, n)
    freqs = np.fft.rfftfreq(n, 1 / rate)
    return freqs, 2 * np.abs(spectrum) / w.sum()


def spin_frequency(xyz, rate):
    """Tallest peak of the X, Y and Z spectra combined, inside F0_RANGE."""
    freqs, ax = amplitude_spectrum(xyz[:, 0], rate)
    _, ay = amplitude_spectrum(xyz[:, 1], rate)
    _, az = amplitude_spectrum(xyz[:, 2], rate)
    combined = np.sqrt(ax**2 + ay**2 + az**2)
    band = (freqs > F0_RANGE[0]) & (freqs < F0_RANGE[1])
    return freqs[band][np.argmax(combined[band])]


# ------------------------------------------------------------ 4. amplitudes
def amplitude_at(z, rate, f0):
    """Amplitude (g) of z at exactly f0: the one-frequency sum with a Hann
    window, t = n / rate."""
    z = z - z.mean()
    w = np.hanning(len(z))
    t = np.arange(len(z)) / rate
    return 2 * np.abs(np.sum(w * z * np.exp(-2j * np.pi * f0 * t))) / w.sum()


RNG = np.random.default_rng(0)    # fixed seed, so every run of the script gives the same error bars


def bootstrap_error(amp_a, amp_b, resamples=2000):
    """Standard error of B/A (mean B / mean A) by bootstrapping: pick the step's
    chunks again at random, with repeats, many times, and see how much B/A moves.
    A and B from the same chunk stay together, so their shared ups and downs cancel."""
    n = len(amp_a)
    ratios = []
    for _ in range(resamples):
        pick = RNG.integers(0, n, n)
        ratios.append(amp_b[pick].mean() / amp_a[pick].mean())
    return float(np.std(ratios, ddof=1))


def analyse_run(filename):
    """Return (list of per-step results, frames in A, frames in B, error frames)."""
    a_table, b_table, errors = read_run(filename)
    a_tags, a_xyz, a_limit, a_glitch = clean_sensor(a_table)
    b_tags, b_xyz, b_limit, b_glitch = clean_sensor(b_table)
    a_chunk = a_tags // CHUNK_COUNTS
    b_chunk = b_tags // CHUNK_COUNTS

    chunks_per_step = STEP_COUNTS // CHUNK_COUNTS          # 16
    settle_chunks = SETTLE_COUNTS // CHUNK_COUNTS          # 2
    steps = []
    for step in range(N_STEPS):
        first = step * chunks_per_step + settle_chunks
        last = (step + 1) * chunks_per_step                # not included
        in_step = (a_chunk >= first) & (a_chunk < last)

        # Spin frequency from A over the whole step, leaving out readings at the limit.
        usable = in_step & ~a_limit
        f0 = spin_frequency(a_xyz[usable], RATE[0]) if usable.sum() > 1000 else float("nan")

        amp_a, amp_b = [], []
        for chunk in range(first, last):
            ca = a_chunk == chunk
            cb = b_chunk == chunk
            if ca.sum() < MIN_READINGS or cb.sum() < MIN_READINGS:
                continue                                   # readings missing
            if a_limit[ca].any() or b_limit[cb].any():
                continue                                   # a sensor hit +-2 g: true value unknown
            if a_glitch[ca].mean() > MAX_GLITCH_FRACTION or b_glitch[cb].mean() > MAX_GLITCH_FRACTION:
                continue                                   # too corrupted to trust
            amp_a.append(amplitude_at(a_xyz[ca, 2], RATE[0], f0))
            amp_b.append(amplitude_at(b_xyz[cb, 2], RATE[1], f0))

        result = {"step": step, "f0": f0, "chunks": len(amp_a),
                  "A": None, "B": None, "ratio": None, "err": None}
        if len(amp_a) >= MIN_CHUNKS:
            amp_a, amp_b = np.array(amp_a), np.array(amp_b)
            result["A"] = amp_a.mean()
            result["B"] = amp_b.mean()
            result["ratio"] = amp_b.mean() / amp_a.mean()
            result["err"] = bootstrap_error(amp_a, amp_b)
        steps.append(result)
    return steps, len(a_table), len(b_table), errors


# ------------------------------------------------------------ 5. CSV
def write_csv(all_results, path="results.csv"):
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["mount", "run", "file", "step", "f0_Hz", "chunks_used",
                      "A_amp_g", "B_amp_g", "B_over_A", "B_over_A_std_err"])
        for mount, run, filename, s in all_results:
            fmt = lambda v, p: "" if v is None else f"{v:.{p}f}"
            out.writerow([mount, run, filename, s["step"], f"{s['f0']:.2f}", s["chunks"],
                          fmt(s["A"], 5), fmt(s["B"], 5), fmt(s["ratio"], 4), fmt(s["err"], 4)])
    print(f"Saved {path}")


# ------------------------------------------------------------ 6. plot
def plot(all_results, path="transmissibility.png"):
    fig, ax = plt.subplots(figsize=(8, 5), dpi=150)

    for mount in ("tape", "pads"):
        pts = [s for m, _, _, s in all_results if m == mount and s["ratio"] is not None]
        ax.errorbar([s["f0"] for s in pts], [s["ratio"] for s in pts],
                    yerr=[s["err"] for s in pts], linestyle="none",
                    markersize=6, markeredgecolor="white", markeredgewidth=0.8,
                    elinewidth=1, capsize=2,
                    **MOUNT_STYLE[mount], ecolor=MOUNT_STYLE[mount]["color"])
        ax.plot([], [], linestyle="none", markersize=6, markeredgecolor="white",
                markeredgewidth=0.8, label=MOUNT_LABEL[mount], **MOUNT_STYLE[mount])   # legend entry

    # Reference lines
    ax.axhline(1, color=RULE, linewidth=1, linestyle="--", zorder=0)
    ax.text(25.6, 0.93, "B/A = 1: cup shakes as much as the board",
            color=TEXT_2, fontsize=8, ha="left", va="top")
    ax.axvline(25, color=RULE, linewidth=1, linestyle=":", zorder=0)
    ax.text(25.4, 0.055, "pad bounce\n(tap test, 25 Hz)", color=TEXT_2, fontsize=8,
            ha="left", va="bottom")

    # Direct labels beside each cloud of points
    ax.text(53.8, 9.8, "Tape mount", color=TEXT, fontsize=9, fontweight="bold",
            ha="right", va="center")
    ax.text(53.6, 0.112, "Foam pads", color=TEXT, fontsize=9, fontweight="bold",
            ha="right", va="center")

    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlim(24, 66)
    ax.set_ylim(0.05, 20)
    xt = [25, 30, 35, 40, 45, 50, 55, 60, 65]
    yt = [0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20]
    ax.xaxis.set_major_locator(FixedLocator(xt))
    ax.xaxis.set_minor_locator(NullLocator())
    ax.yaxis.set_major_locator(FixedLocator(yt))
    ax.yaxis.set_minor_locator(NullLocator())
    plain = FuncFormatter(lambda v, _: f"{v:g}")
    ax.xaxis.set_major_formatter(plain)
    ax.yaxis.set_major_formatter(plain)

    ax.set_xlabel("Motor spin frequency (Hz)", color=TEXT)
    ax.set_ylabel("B/A, vertical (cup ÷ board beside the motor)", color=TEXT)
    ax.set_title("How much vertical vibration reaches the cup: tape mount vs foam pads",
                 color=TEXT, fontsize=11, loc="left")
    ax.grid(True, color="#e6e6e6", linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(RULE)
    ax.tick_params(colors=TEXT_2, labelsize=8)
    ax.legend(loc="upper left", bbox_to_anchor=(0.2, 1.0), frameon=False, fontsize=9,
              labelcolor=TEXT)

    fig.text(0.01, 0.01,
             "3 sweeps per mount. Error bars: bootstrap standard error over each step's 0.5 s chunks (random scatter only). "
             "Steps above 59 Hz (tape) and 64 Hz (pads)\nare left out: sensor A hit its ±2 g limit "
             "or motor noise corrupted too many readings.",
             color=TEXT_2, fontsize=7, ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(path)
    print(f"Saved {path}")


# ------------------------------------------------------------ main
def main():
    all_results = []
    for filename, mount, run in RUNS:
        steps, n_a, n_b, errors = analyse_run(filename)
        used = sum(s["ratio"] is not None for s in steps)
        print(f"\n{filename}  ({mount} run {run}): A {n_a} frames, B {n_b} frames, "
              f"{errors} error frames, {used} of {N_STEPS} steps usable")
        print("  step   f0 (Hz)  chunks   A (g)     B (g)     B/A")
        for s in steps:
            if s["ratio"] is None:
                print(f"  {s['step']:>4}   {s['f0']:6.2f}   {s['chunks']:>4}    dropped")
            else:
                print(f"  {s['step']:>4}   {s['f0']:6.2f}   {s['chunks']:>4}    "
                      f"{s['A']:.4f}    {s['B']:.4f}    {s['ratio']:.3f} ± {s['err']:.3f}")
            all_results.append((mount, run, filename, s))
    print()
    write_csv(all_results)
    plot(all_results)


if __name__ == "__main__":
    main()
