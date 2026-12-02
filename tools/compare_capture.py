"""Capture and plot the BMP581 vs BMP388 barometer comparison.

Upload the sensor_compare firmware first, then CLOSE the PlatformIO serial
monitor (only one program can hold the serial port at a time).

Usage:
    python tools/compare_capture.py COM5                  # capture 60 s, then plot
    python tools/compare_capture.py COM5 --seconds 300    # longer capture
    python tools/compare_capture.py --file data/compare_20261129_101500.csv

Find the COM port in the PlatformIO "Devices" list or Windows Device Manager.

Needs:  pip install pyserial numpy matplotlib

What the plots show:
    1. Altitude from each sensor, relative to its own starting value.
    2. Noise: each trace with its slow drift removed (a straight-line fit),
       so only the sample-to-sample jitter is left.
    3. Histogram of that noise. A narrower spike = a quieter sensor.
"""

import argparse
import csv
import datetime
import pathlib
import sys
import time

import numpy as np

COLUMNS = ["t_ms", "p581_hPa", "p388_hPa", "t581_C", "t388_C"]
SEA_LEVEL_HPA = 1013.25


def capture(port: str, seconds: float, out_path: pathlib.Path) -> int:
    import serial  # pyserial

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 1
    # Leave DTR/RTS low so opening the port doesn't reset the ESP32-C3 or
    # drop it into the bootloader.
    ser.dtr = False
    ser.rts = False
    ser.open()

    rows = 0
    end = time.time() + seconds
    print(f"Capturing {seconds:.0f} s from {port} -> {out_path}")
    with ser, open(out_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        while time.time() < end:
            line = ser.readline().decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith("#") or line.startswith("t_ms"):
                print(line)  # stats and status lines from the board
                continue
            parts = line.split(",")
            if len(parts) != len(COLUMNS):
                continue
            try:
                [float(p) for p in parts]
            except ValueError:
                continue
            writer.writerow(parts)
            rows += 1
    print(f"Saved {rows} samples.")
    return rows


def altitude_m(pressure_hpa: np.ndarray) -> np.ndarray:
    return 44330.0 * (1.0 - np.power(pressure_hpa / SEA_LEVEL_HPA, 0.1903))


def detrend(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Remove a straight-line fit (slow weather/temperature drift)."""
    slope, intercept = np.polyfit(t, y, 1)
    return y - (slope * t + intercept)


def analyze(csv_path: pathlib.Path, show: bool = True) -> dict:
    data = np.genfromtxt(csv_path, delimiter=",", names=True)
    if data.size < 10:
        sys.exit(f"Not enough samples in {csv_path} ({data.size}).")

    t = (data["t_ms"] - data["t_ms"][0]) / 1000.0
    p581 = data["p581_hPa"]
    p388 = data["p388_hPa"]
    alt581 = altitude_m(p581)
    alt388 = altitude_m(p388)

    noise581 = detrend(t, alt581)
    noise388 = detrend(t, alt388)

    results = {
        "samples": int(data.size),
        "duration_s": float(t[-1]),
        "noise581_cm": float(np.std(noise581, ddof=1) * 100),
        "noise388_cm": float(np.std(noise388, ddof=1) * 100),
        "noise581_pa": float(np.std(detrend(t, p581 * 100), ddof=1)),
        "noise388_pa": float(np.std(detrend(t, p388 * 100), ddof=1)),
        "offset_pa": float(np.mean(p581 - p388) * 100),
        "offset_m": float(np.mean(alt581 - alt388)),
    }
    ratio = (results["noise388_cm"] / results["noise581_cm"]
             if results["noise581_cm"] > 0 else float("nan"))

    print()
    print(f"{results['samples']} samples over {results['duration_s']:.1f} s")
    print(f"  BMP581 noise: {results['noise581_cm']:6.1f} cm  ({results['noise581_pa']:.2f} Pa)")
    print(f"  BMP388 noise: {results['noise388_cm']:6.1f} cm  ({results['noise388_pa']:.2f} Pa)")
    print(f"  BMP388 is {ratio:.1f}x noisier")
    print(f"  Mean offset 581-388: {results['offset_pa']:+.1f} Pa ({results['offset_m']:+.2f} m)")

    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 10))
    fig.suptitle(f"BMP581 vs BMP388 - {csv_path.name}")

    ax = axes[0]
    ax.plot(t, alt388 - alt388[0], label="BMP388", color="tab:orange", linewidth=0.8)
    ax.plot(t, alt581 - alt581[0], label="BMP581", color="tab:blue", linewidth=0.8)
    ax.set_ylabel("Altitude change (m)")
    ax.set_xlabel("Time (s)")
    ax.legend()
    ax.grid(alpha=0.3)

    ax = axes[1]
    ax.plot(t, noise388 * 100, label=f"BMP388 ({results['noise388_cm']:.1f} cm)",
            color="tab:orange", linewidth=0.8)
    ax.plot(t, noise581 * 100, label=f"BMP581 ({results['noise581_cm']:.1f} cm)",
            color="tab:blue", linewidth=0.8)
    ax.set_ylabel("Noise (cm)")
    ax.set_xlabel("Time (s)")
    ax.legend()
    ax.grid(alpha=0.3)

    ax = axes[2]
    lim = max(np.max(np.abs(noise388)), np.max(np.abs(noise581))) * 100
    bins = np.linspace(-lim, lim, 60)
    ax.hist(noise388 * 100, bins=bins, alpha=0.6, label="BMP388", color="tab:orange")
    ax.hist(noise581 * 100, bins=bins, alpha=0.6, label="BMP581", color="tab:blue")
    ax.set_xlabel("Noise (cm)")
    ax.set_ylabel("Samples")
    ax.legend()
    ax.grid(alpha=0.3)

    fig.tight_layout()
    png_path = csv_path.with_suffix(".png")
    fig.savefig(png_path, dpi=120)
    print(f"Plot saved to {png_path}")
    if show:
        plt.show()
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", help="Serial port, e.g. COM5")
    parser.add_argument("--seconds", type=float, default=60, help="Capture length (default 60)")
    parser.add_argument("--file", type=pathlib.Path, help="Plot an existing CSV instead of capturing")
    parser.add_argument("--no-show", action="store_true", help="Save the plot without opening a window")
    args = parser.parse_args()

    if args.file:
        csv_path = args.file
    else:
        if not args.port:
            parser.error("give a serial port (e.g. COM5) or --file")
        data_dir = pathlib.Path(__file__).resolve().parent.parent / "data"
        data_dir.mkdir(exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = data_dir / f"compare_{stamp}.csv"
        if capture(args.port, args.seconds, csv_path) < 10:
            sys.exit("Too few samples captured - is the sensor_compare firmware running "
                     "and the serial monitor closed?")

    analyze(csv_path, show=not args.no_show)


if __name__ == "__main__":
    main()
