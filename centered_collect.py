#!/usr/bin/env python3
"""
centered_collect.py  —  Basketball Shot Classifier data collection
COMP_SCI 396/496

Designed for use with  centered_collector.ino  (NOT shot_data_collector.ino).

Every capture window is exactly 1 second, centered on the impact:
    audio[0:8000]     = 0.5 s before the shot  (should be near-silent)
    audio[8000]       = the trigger / impact moment
    audio[8001:16000] = 0.5 s after  the shot  (clang + decay)
    (same structure for piezo at 2 kHz: trigger at index 1000)

This centering is what makes the data genuinely useful for ML:
    - Rise time, onset shape, and decay can all be measured precisely.
    - The pre-trigger silence acts as a built-in sanity check per shot.
    - The trigger_frame fields in every .npz tell feature extraction code
      exactly where to look for the impact.

Per shot the script saves:
    data/<session>/<id>_<label>.npz   ← the ML file (int16 audio, uint16 piezo)
    data/<session>/<id>_<label>.wav   ← audio only, so you can LISTEN to it
And appends one row to  data/index.csv

Usage
-----
    python centered_collect.py
    python centered_collect.py --port COM5
    python centered_collect.py --port /dev/ttyUSB0

Requires:  pip install pyserial numpy

NOTE  Close the Arduino Serial Monitor before running this.
      Do NOT use this script with shot_data_collector.ino — the audio
      format changed from int32 to int16 between the two firmwares.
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

BAUD = 500000   # must match Serial.begin() in centered_collector.ino

# Shot classes.  Keys are the single character you type to label a shot.
LABELS = {
    "m": "rim_make",
    "x": "rim_miss",
    "s": "swish_make",
    "b": "backboard_make",
    "v": "backboard_miss",
    "n": "noise",
}


# ─────────────────────────── serial helpers ──────────────────────────────

def pick_port(arg_port):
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
    """
    Block until one complete #EVT...#EOE event arrives.
    Returns a dict with keys: meta, audio (np.int16), piezo1 (np.uint16),
    piezo2 (np.uint16).
    """
    # Ignore everything until an event starts.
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
                continue
            if mode == "a":
                audio.append(value)
            elif mode == "p1":
                p1.append(value)
            elif mode == "p2":
                p2.append(value)

    return {
        "meta":   meta,
        # Audio is int16 (firmware sends raw[i] >> 16, range ±32767)
        "audio":  np.array(audio, dtype=np.int16),
        "piezo1": np.array(p1,    dtype=np.uint16),
        "piezo2": np.array(p2,    dtype=np.uint16),
    }


# ─────────────────────────── save helpers ────────────────────────────────

def save_wav(path, audio_int16, sr):
    """
    Write a 16-bit WAV for listening / sanity-checking.
    The audio is already int16 from the firmware so no scaling is needed.
    Use the .npz file (not this WAV) for ML feature extraction.
    """
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes(audio_int16.astype("<i2").tobytes())


def compute_split_peaks(audio, piezo1, piezo2, trigger_a, trigger_p):
    """
    Return pre- and post-trigger peaks for display.
    These are useful for labeling: pre should be near-silent,
    post should show the impact.
    """
    pre_audio  = audio[:trigger_a]
    post_audio = audio[trigger_a:]
    pre_peak_a  = int(np.max(np.abs(pre_audio)))  if len(pre_audio)  else 0
    post_peak_a = int(np.max(np.abs(post_audio))) if len(post_audio) else 0

    pre_p1  = int(np.max(piezo1[:trigger_p]))  if trigger_p > 0 else 0
    post_p1 = int(np.max(piezo1[trigger_p:]))  if trigger_p < len(piezo1) else 0
    pre_p2  = int(np.max(piezo2[:trigger_p]))  if trigger_p > 0 else 0
    post_p2 = int(np.max(piezo2[trigger_p:]))  if trigger_p < len(piezo2) else 0

    return pre_peak_a, post_peak_a, pre_p1, post_p1, pre_p2, post_p2


# ─────────────────────────── main ────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port",    default=None)
    ap.add_argument("--session", default=None)
    args = ap.parse_args()

    port    = pick_port(args.port)
    session = args.session or datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    shooter = input("Who is shooting this session? ").strip() or "unknown"

    outdir = os.path.join("data", session)
    os.makedirs(outdir, exist_ok=True)
    index_path  = os.path.join("data", "index.csv")
    write_header = not os.path.exists(index_path)

    print(f"\nConnecting to {port} at {BAUD} baud ...")
    try:
        ser = serial.Serial(port, BAUD, timeout=2)
    except serial.SerialException as e:
        sys.exit(f"Could not open {port}: {e}\n"
                 f"(Is the Arduino Serial Monitor still open? Close it.)")
    time.sleep(0.6)
    ser.reset_input_buffer()

    print("Connected.\n")
    print("Wait about 1 second for the pre-trigger buffer to fill, then shoot.")
    print("Each capture window: 0.5 s before impact + 0.5 s after impact.\n")
    print("Labels after each shot:")
    print("   m = rim_make       x = rim_miss      s = swish_make")
    print("   b = backboard_make v = backboard_miss n = noise")
    print("   d = discard        q = quit\n")

    index_f = open(index_path, "a", newline="")
    index_w = csv.writer(index_f)
    if write_header:
        index_w.writerow([
            "event_id", "session", "datetime", "label", "shooter",
            "trigger", "trigger_audio_frame", "trigger_piezo_frame",
            "pre_peak_audio", "post_peak_audio",
            "pre_peak_p1", "post_peak_p1",
            "pre_peak_p2", "post_peak_p2",
            "sr_audio", "sr_piezo", "n_audio", "n_piezo",
            "audio_dtype", "npz_file", "notes",
        ])

    count = 0
    tally = {name: 0 for name in LABELS.values()}

    try:
        while True:
            print("Waiting for a shot ...  (Ctrl-C to quit)")
            ev   = read_event(ser)
            meta = ev["meta"]
            na   = len(ev["audio"])
            np1  = len(ev["piezo1"])
            np2  = len(ev["piezo2"])

            # ── validate lengths ────────────────────────────────────────
            exp_a = int(meta.get("n_audio", 0))
            exp_p = int(meta.get("n_piezo", 0))
            if na != exp_a or np1 != exp_p or np2 != exp_p:
                print(f"  ! Incomplete capture (audio {na}/{exp_a}, "
                      f"piezo {np1}/{exp_p}) — skipping.\n")
                continue

            # ── trigger position ────────────────────────────────────────
            trig_a = int(meta.get("trigger_audio", exp_a // 2))
            trig_p = int(meta.get("trigger_piezo", exp_p // 2))

            # ── split peaks for display ─────────────────────────────────
            pre_pa, post_pa, pre_p1, post_p1, pre_p2, post_p2 = \
                compute_split_peaks(ev["audio"], ev["piezo1"], ev["piezo2"],
                                    trig_a, trig_p)

            print(f"\n>>> SHOT CAPTURED   trigger={meta.get('trig', '?')}")
            print(f"    Pre-trigger  │ audio peak = {pre_pa:>7}  "
                  f"p1 = {pre_p1:>5}  p2 = {pre_p2:>5}")
            print(f"    Post-trigger │ audio peak = {post_pa:>7}  "
                  f"p1 = {post_p1:>5}  p2 = {post_p2:>5}")

            # Sanity check: pre should be much quieter than post.
            if pre_pa > post_pa * 0.5 and post_pa > 0:
                print("    ⚠  Pre-trigger was not much quieter than post —"
                      " the impact may have started before the window.")

            # ── label prompt ────────────────────────────────────────────
            while True:
                key = input("\n  Label [m/x/s/b/v/n, d=discard, q=quit]: "
                            ).strip().lower()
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
                    eid  = f"evt_{count:04d}_{stamp}"
                    base = f"{eid}_{label}"
                    npz_path = os.path.join(outdir, base + ".npz")
                    wav_path = os.path.join(outdir, base + ".wav")
                    sr_a = int(meta.get("sr_audio", 16000))
                    sr_p = int(meta.get("sr_piezo",  2000))

                    # ── save .npz ───────────────────────────────────────
                    # audio dtype is int16 (firmware sends raw >> 16).
                    # trigger_audio_frame and trigger_piezo_frame tell the
                    # ML code exactly where the impact is in each window.
                    np.savez(
                        npz_path,
                        audio              = ev["audio"],    # int16, 16 kHz
                        piezo1             = ev["piezo1"],   # uint16, 2 kHz
                        piezo2             = ev["piezo2"],   # uint16, 2 kHz
                        sr_audio           = sr_a,
                        sr_piezo           = sr_p,
                        trigger_audio_frame= trig_a,         # = 8000
                        trigger_piezo_frame= trig_p,         # = 1000
                        label              = label,
                        trigger            = meta.get("trig", ""),
                        session            = session,
                        shooter            = shooter,
                    )

                    # ── save .wav for listening ─────────────────────────
                    save_wav(wav_path, ev["audio"], sr_a)

                    # ── append to index.csv ─────────────────────────────
                    index_w.writerow([
                        eid, session,
                        datetime.datetime.now().isoformat(timespec="seconds"),
                        label, shooter, meta.get("trig", ""),
                        trig_a, trig_p,
                        pre_pa, post_pa,
                        pre_p1, post_p1,
                        pre_p2, post_p2,
                        sr_a, sr_p, na, np1,
                        "int16",
                        os.path.relpath(npz_path),
                        "",
                    ])
                    index_f.flush()

                    counts = "  ".join(f"{k}:{v}" for k, v in tally.items())
                    print(f"  Saved {base}")
                    print(f"  Session totals → {counts}\n")
                    break
                print("  Unknown key. Use  m / x / s / b / v / n / d / q.")

    except KeyboardInterrupt:
        print("\nSession ended.")
    finally:
        index_f.close()
        ser.close()
        print(f"Saved {count} labeled shots in {outdir}")
        print(f"Master catalog: {index_path}")


if __name__ == "__main__":
    main()
