"""Download a flight from the AVBOARD logger and plot it.

CLOSE the PlatformIO serial monitor first (only one program can hold the port).

Usage:
    python tools/download_flight.py COM5              # download the latest flight, then plot
    python tools/download_flight.py COM5 --flight 3   # download flight_003
    python tools/download_flight.py COM5 --list       # just list what's on the board
    python tools/download_flight.py COM5 --status     # sensors, storage and armed state
    python tools/download_flight.py COM5 --erase      # erase ALL flights (asks first)
    python tools/download_flight.py --file data/flight_003.csv   # plot a saved file

Saved CSVs go in the project's data/ folder, named after the flight.

Needs:  pip install pyserial numpy matplotlib
"""

import argparse
import pathlib
import re
import sys
import time

import numpy as np

DATA_DIR = pathlib.Path(__file__).resolve().parent.parent / "data"


def open_port(port: str):
    import serial  # pyserial

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.5
    # Leave DTR/RTS low so opening the port doesn't reset the ESP32-C3.
    ser.dtr = False
    ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        if "denied" in str(e).lower() or "busy" in str(e).lower():
            sys.exit(f"{port} is already in use - close the PlatformIO serial monitor "
                     "(Ctrl+C in its terminal) and try again.")
        sys.exit(f"Couldn't open {port}: {e}\nCheck the port name in Device Manager "
                 "or the PlatformIO Devices list.")
    time.sleep(0.3)
    ser.reset_input_buffer()
    return ser


def send(ser, command: str) -> None:
    ser.write((command + "\n").encode())
    ser.flush()


def read_for(ser, seconds: float) -> list:
    lines = []
    end = time.time() + seconds
    while time.time() < end:
        line = ser.readline().decode(errors="replace").rstrip("\r\n")
        if line:
            lines.append(line)
    return lines


def show_status(ser) -> None:
    send(ser, "status")
    for line in read_for(ser, 1.0):
        if not line.startswith("#  ") or "|" not in line:
            print(line)


def erase_all(ser) -> None:
    """Erases every flight on the board, after the user confirms, and re-arms it."""
    list_flights(ser)
    answer = input("\nThis PERMANENTLY ERASES every flight listed above.\n"
                   "Download anything you want to keep first.\n"
                   "Type ERASE (capitals) to continue, anything else to cancel: ")
    if answer.strip() != "ERASE":
        print("Cancelled - nothing was erased.")
        return
    send(ser, "disarm")
    replies = read_for(ser, 0.5)
    if any("in flight" in r for r in replies):
        sys.exit("The board thinks it is in flight - wait for it to land (or power-cycle it) and try again.")
    send(ser, "format YES")
    end = time.time() + 15
    result = None
    while time.time() < end and result is None:
        line = ser.readline().decode(errors="replace").rstrip("\r\n")
        if "storage formatted" in line:
            result = True
        elif "FORMAT FAILED" in line or "first" in line:
            result = False
            print(f"Board says: {line}")
    send(ser, "arm")
    read_for(ser, 0.5)
    if result:
        print("All flights erased. The board is armed again and ready for the next flight.")
    else:
        sys.exit("Erase did not complete - try again, or use the serial monitor.")


def list_flights(ser) -> None:
    send(ser, "list")
    for line in read_for(ser, 1.0):
        if not line.startswith("#  ") or "|" not in line:  # skip live-readout lines
            print(line)


HEADER_PREFIX = "t_s,"
# 12 columns before the BMP388 was added, 16 after (p2_hPa, temp2_C, agl2_m, baro2_ok).
KNOWN_COLUMN_COUNTS = (12, 16)


def checksum_ok(line: str):
    """Returns (data_without_checksum, ok). Lines without '*XX' are from older
    firmware: accept them if the column count is one we know."""
    if "*" in line:
        data, _, given = line.rpartition("*")
        value = 0
        for ch in data:
            value ^= ord(ch)
        try:
            return data, int(given, 16) == value
        except ValueError:
            return data, False
    return line, line.count(",") + 1 in KNOWN_COLUMN_COUNTS


def clean(lines):
    """Splits a dump into (comment lines, header, good data lines, bad count,
    expected record count from the END line or None)."""
    comments, good = [], []
    header = None
    bad = 0
    expected = None
    for line in lines:
        if not line:
            continue
        if line.startswith("#"):
            m = re.match(r"# END (\d+) records", line)
            if m:
                expected = int(m.group(1))
            elif not (line.startswith("#  ") and "|" in line):  # drop live-readout lines
                comments.append(line)
            continue
        if line.startswith(HEADER_PREFIX):
            header = line
            continue
        data, ok = checksum_ok(line)
        columns = header.count(",") + 1 if header else None
        n = data.count(",") + 1
        if ok and (n == columns if columns else n in KNOWN_COLUMN_COUNTS):
            good.append(data)
        else:
            bad += 1
    return comments, header, good, bad, expected


def dump_once(ser, flight):
    """Requests one dump; returns (flight name, raw lines)."""
    ser.reset_input_buffer()
    send(ser, f"dump {flight}" if flight else "dump")
    lines = []
    name = None
    last_data = time.time()
    while True:
        line = ser.readline().decode(errors="replace").rstrip("\r\n")
        if line:
            last_data = time.time()
            m = re.match(r"# file (\S+)", line)
            if m:
                name = m.group(1)
            if name is None and line.startswith("#") and not line.startswith("#  "):
                # Error before the dump started (no such flight, still recording...)
                if any(s in line for s in ("no such", "still recording", "can't", "not ",
                                           "unsupported")):
                    sys.exit(f"Board says: {line}")
            if name is not None:
                lines.append(line)
            if line.startswith("# END"):
                return name, lines
        elif time.time() - last_data > 5:
            sys.exit("Timed out waiting for the dump - is the logger firmware running?")


def download(ser, flight, attempts: int = 3) -> pathlib.Path:
    best = None
    for attempt in range(1, attempts + 1):
        name, raw = dump_once(ser, flight)
        comments, header, good, bad, expected = clean(raw)
        missing = (expected - len(good)) if expected is not None else 0
        if best is None or len(good) > len(best[3]):
            best = (name, comments, header, good, bad, expected)
        if bad == 0 and missing <= 0:
            break
        print(f"Attempt {attempt}: {bad} damaged line(s), {missing} record(s) missing"
              + (" - downloading again..." if attempt < attempts else ""))
        flight = name  # re-request the same flight even if 'latest' was asked for

    name, comments, header, good, bad, expected = best
    if header is None:
        sys.exit("The dump had no column header - is the logger firmware up to date?")

    DATA_DIR.mkdir(exist_ok=True)
    out = DATA_DIR / (pathlib.Path(name).stem + ".csv")
    body = comments + [header] + good
    if expected is not None and len(good) < expected:
        body.append(f"# WARNING {expected - len(good)} of {expected} records were damaged "
                    "in transfer and left out")
    out.write_text("\n".join(body) + "\n")
    if expected is None or len(good) == expected:
        print(f"Saved {out}  ({len(good)} records, all checksums OK)")
    else:
        print(f"Saved {out}  ({len(good)} of {expected} records - some were damaged, "
              "see the warning in the file)")
    return out


def plot(csv_path: pathlib.Path, show: bool = True) -> None:
    comments, header, good, bad, _ = clean(csv_path.read_text().splitlines())
    if header is None:
        sys.exit(f"{csv_path} has no column header.")
    if bad:
        print(f"Note: skipped {bad} damaged line(s) in {csv_path.name}")
    data = np.genfromtxt([header] + good, delimiter=",", names=True)
    if data.size < 2:
        sys.exit(f"{csv_path} has no samples.")

    t = data["t_s"]
    agl = data["agl_m"]
    imu = data["imu_ok"] > 0
    # Second barometer (BMP388), in files from the firmware that logs it.
    if "agl2_m" in data.dtype.names:
        baro2 = (data["baro2_ok"] > 0) & np.isfinite(data["agl2_m"])
        agl2 = np.where(baro2, data["agl2_m"], np.nan)
    else:
        baro2 = np.zeros(data.size, dtype=bool)
        agl2 = None
    amag = np.sqrt(data["ax_g"] ** 2 + data["ay_g"] ** 2 + data["az_g"] ** 2)

    dt = np.diff(t)
    period = np.median(dt)
    gaps = int(np.sum(dt > 1.5 * period))

    print()
    print(f"{data.size} samples over {t[-1]:.1f} s (median period {period * 1000:.0f} ms, "
          f"{gaps} gaps longer than 1.5 periods, longest {dt.max() * 1000:.0f} ms)")
    i_apogee = int(np.nanargmax(agl))
    print(f"Max altitude above ground: {agl[i_apogee]:.1f} m ({agl[i_apogee] * 3.28084:.0f} ft) "
          f"at t = {t[i_apogee]:.2f} s  (BMP581)")
    if baro2.any():
        i_ap2 = int(np.nanargmax(agl2))
        both = baro2 & np.isfinite(agl)
        diff = agl[both] - agl2[both]
        print(f"BMP388 max altitude:       {agl2[i_ap2]:.1f} m at t = {t[i_ap2]:.2f} s  "
              f"(apogee difference {agl[i_apogee] - agl2[i_ap2]:+.1f} m)")
        print(f"BMP581 - BMP388 altitude:  mean {np.mean(diff):+.2f} m, "
              f"largest {diff[np.argmax(np.abs(diff))]:+.2f} m, "
              f"BMP388 missing {int(np.sum(~baro2))} of {data.size} samples")
    if imu.any():
        i_amax = int(np.nanargmax(np.where(imu, amag, np.nan)))
        print(f"Max total acceleration: {amag[i_amax]:.1f} g at t = {t[i_amax]:.2f} s")

    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = 2 if imu.any() else 1
    fig, axes = plt.subplots(rows, 1, figsize=(10, 4 * rows), sharex=True, squeeze=False)
    axes = axes[:, 0]
    fig.suptitle(csv_path.stem)

    axes[0].plot(t, agl, linewidth=0.9, label="BMP581")
    if baro2.any():
        axes[0].plot(t, agl2, linewidth=0.9, linestyle="--", color="tab:orange", label="BMP388")
        axes[0].legend(loc="upper right")
    axes[0].plot(t[i_apogee], agl[i_apogee], "v", color="tab:red")
    axes[0].set_ylabel("Altitude above ground (m)")
    axes[0].grid(alpha=0.3)

    if imu.any():
        axes[1].plot(t[imu], amag[imu], linewidth=0.9, color="tab:green")
        axes[1].set_ylabel("Total acceleration |a| (g)")
        axes[1].grid(alpha=0.3)
    axes[-1].set_xlabel("Time since start of recording (s)")

    fig.tight_layout()
    png = csv_path.with_suffix(".png")
    fig.savefig(png, dpi=120)
    print(f"Plot saved to {png}")
    if show:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", help="Serial port, e.g. COM5")
    parser.add_argument("--flight", help="Flight number or name (default: latest)")
    parser.add_argument("--list", action="store_true", help="List flights on the board and exit")
    parser.add_argument("--status", action="store_true",
                        help="Show sensor/storage status and exit")
    parser.add_argument("--erase", action="store_true",
                        help="Erase ALL flights on the board (asks to confirm) and re-arm")
    parser.add_argument("--file", type=pathlib.Path, help="Plot a saved CSV instead of downloading")
    parser.add_argument("--no-show", action="store_true", help="Save the plot without opening a window")
    args = parser.parse_args()

    if args.file:
        plot(args.file, show=not args.no_show)
        return
    if not args.port:
        parser.error("give a serial port (e.g. COM5) or --file")

    with open_port(args.port) as ser:
        if args.status:
            show_status(ser)
            return
        if args.erase:
            erase_all(ser)
            return
        list_flights(ser)
        if args.list:
            return
        csv_path = download(ser, args.flight)
    plot(csv_path, show=not args.no_show)


if __name__ == "__main__":
    main()
