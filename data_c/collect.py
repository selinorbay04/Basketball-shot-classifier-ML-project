#!/usr/bin/env python3
"""
collect.py  -  Basketball Shot Classifier data collection
COMP_SCI 396/496

Receives 1-second shot windows from the ESP32 (running shot_data_collector.ino)
over the USB cable, lets you label each shot from the keyboard, and saves it
in a way the machine-learning code can reuse directly.

USAGE
    python collect.py                       # lists ports, you pick one
    python collect.py --port COM5           # Windows  example
    python collect.py --port /dev/ttyUSB0   # Linux    example
    python collect.py --port /dev/cu.usbserial-0001   # macOS example

For every shot you keep, it writes into  data/<session>/ :
    <id>_<label>.npz   numpy arrays + metadata   <- THIS is what ML code loads
    <id>_<label>.wav   audio only, so you can LISTEN and sanity-check
and appends one row to  data/index.csv  (the master catalog of every shot).

REQUIRES
    pip install pyserial numpy

NOTE
    Close the Arduino IDE's Serial Monitor before running this. Only one
    program can use the serial port at a time.
"""

import argparse
import csv
import datetime
import os
import sys
import time
import wave

import numpy as np
import serial
import serial.tools.list_ports

# Must match Serial.begin(...) in shot_data_collector.ino.
# If the serial data looks like garbage, set this to 230400 (and change the
# firmware to match), or 115200 as a last resort.
BAUD = 500000

# keyboard key  ->  class label
LABELS = {
    "m": "rim_make",
    "x": "rim_miss",
    "s": "swish_make",
    "b": "backboard_make",
    "v": "backboard_miss",
    "n": "noise",
}


def pick_port(arg_port):
    """Return the serial port to use, asking the user if not given."""
    if arg_port:
        return arg_port
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        sys.exit("No serial ports found. Plug in the ESP32 and try again.")
    print("Available serial ports:")
    for i, p in enumerate(ports):
        print(f"  [{i}]  {p.device}   {p.description}")
    while True:
        choice = input("Pick the ESP32's port number: ").strip()
        if choice.isdigit() and int(choice) < len(ports):
            return ports[int(choice)].device
        print("  Please type one of the numbers listed above.")


def read_event(ser):
    """Block until one complete '#EVT ... #EOE' event arrives. Return a dict."""
    # Ignore everything (boot messages, banners) until an event starts.
    while True:
        line = ser.readline().decode("ascii", errors="ignore").strip()
        if line == "#EVT":
            break

    meta = {}
    audio, p1, p2 = [], [], []
    mode = None
    while True:
        line = ser.readline().decode("ascii", errors="ignore").strip()
        if line == "":
            continue
        if line.startswith("#META"):
            for tok in line.split()[1:]:
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    meta[k] = v
        elif line == "#A":
            mode = "a"
        elif line == "#P1":
            mode = "p1"
        elif line == "#P2":
            mode = "p2"
        elif line == "#EOE":
            break
        else:
            try:
                value = int(line)
            except ValueError:
                continue  # skip any corrupted line
            if mode == "a":
                audio.append(value)
            elif mode == "p1":
                p1.append(value)
            elif mode == "p2":
                p2.append(value)

    return {
        "meta": meta,
        "audio": np.array(audio, dtype=np.int32),
        "piezo1": np.array(p1, dtype=np.int16),
        "piezo2": np.array(p2, dtype=np.int16),
    }


def save_wav(path, audio_int24, sr):
    """Write a 16-bit WAV so a human can listen to the capture.

    This file is only for sanity-checking. The full-resolution data lives in
    the .npz file -- use that one for machine learning.
    """
    samples = np.clip(audio_int24 >> 8, -32768, 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes(samples.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="serial port of the ESP32")
    ap.add_argument("--session", default=None,
                    help="session name (default: current date-time)")
    args = ap.parse_args()

    port = pick_port(args.port)
    session = args.session or datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    shooter = input("Who is shooting this session? ").strip() or "unknown"

    outdir = os.path.join("data", session)
    os.makedirs(outdir, exist_ok=True)
    index_path = os.path.join("data", "index.csv")
    write_header = not os.path.exists(index_path)

    print(f"\nConnecting to {port} at {BAUD} baud ...")
    try:
        ser = serial.Serial(port, BAUD, timeout=2)
    except serial.SerialException as e:
        sys.exit(f"Could not open {port}: {e}\n"
                 f"(Is the Arduino Serial Monitor still open? Close it.)")
    time.sleep(0.6)            # let the ESP32 finish rebooting
    ser.reset_input_buffer()   # discard boot messages

    print("Connected.\n")
    print("Take shots at the hoop -- each one is captured automatically.")
    print("After every shot, type its label and press Enter:")
    print("   m = rim_make     x = rim_miss     s = swish_make")
    print("   b = backboard_make               v = backboard_miss")
    print("   n = noise        d = discard      q = quit\n")

    index_f = open(index_path, "a", newline="")
    index_w = csv.writer(index_f)
    if write_header:
        index_w.writerow(["event_id", "session", "datetime", "label", "shooter",
                          "trigger", "peak_audio", "peak_p1", "peak_p2",
                          "sr_audio", "sr_piezo", "n_audio", "n_piezo",
                          "npz_file", "notes"])

    count = 0
    tally = {name: 0 for name in LABELS.values()}

    try:
        while True:
            print("Waiting for a shot ...  (Ctrl-C to quit)")
            ev = read_event(ser)
            meta = ev["meta"]
            na = len(ev["audio"])
            np1 = len(ev["piezo1"])
            np2 = len(ev["piezo2"])

            print(f"\n>>> SHOT CAPTURED   trigger={meta.get('trig', '?')}   "
                  f"peak_audio={meta.get('peak_audio', '?')}   "
                  f"peak_p1={meta.get('peak_p1', '?')}   "
                  f"peak_p2={meta.get('peak_p2', '?')}")

            exp_a = int(meta.get("n_audio", 0))
            exp_p = int(meta.get("n_piezo", 0))
            if na != exp_a or np1 != exp_p or np2 != exp_p:
                print(f"  ! Incomplete capture (audio {na}/{exp_a}, "
                      f"piezo {np1}/{exp_p}) -- skipping.\n")
                continue

            while True:
                key = input("  Label [m/x/s/b/n, d=discard, q=quit]: ").strip().lower()
                if key == "q":
                    raise KeyboardInterrupt
                if key == "d":
                    print("  Discarded.\n")
                    break
                if key in LABELS:
                    label = LABELS[key]
                    count += 1
                    tally[label] += 1
                    stamp = datetime.datetime.now().strftime("%H%M%S")
                    eid = f"evt_{count:04d}_{stamp}"
                    base = f"{eid}_{label}"
                    npz_path = os.path.join(outdir, base + ".npz")
                    wav_path = os.path.join(outdir, base + ".wav")
                    sr_a = int(meta.get("sr_audio", 16000))
                    sr_p = int(meta.get("sr_piezo", 2000))

                    np.savez(npz_path,
                             audio=ev["audio"],
                             piezo1=ev["piezo1"],
                             piezo2=ev["piezo2"],
                             sr_audio=sr_a, sr_piezo=sr_p,
                             label=label, trigger=meta.get("trig", ""),
                             session=session, shooter=shooter)
                    save_wav(wav_path, ev["audio"], sr_a)

                    index_w.writerow([eid, session,
                                      datetime.datetime.now().isoformat(timespec="seconds"),
                                      label, shooter, meta.get("trig", ""),
                                      meta.get("peak_audio", ""),
                                      meta.get("peak_p1", ""),
                                      meta.get("peak_p2", ""),
                                      sr_a, sr_p, na, np1,
                                      os.path.relpath(npz_path), ""])
                    index_f.flush()

                    counts = "  ".join(f"{k}:{v}" for k, v in tally.items())
                    print(f"  Saved {base}")
                    print(f"  Session totals -> {counts}\n")
                    break
                print("  Unknown key. Use  m / x / s / b / n / d / q.")
    except KeyboardInterrupt:
        print("\nSession ended.")
    finally:
        index_f.close()
        ser.close()
        print(f"Saved {count} labeled shots into {outdir}")
        print(f"Master catalog: {index_path}")


if __name__ == "__main__":
    main()
