#!/usr/bin/env python3
# Author: Edson Pereira (PY2SDR).
# ep4tx.py -- test driver for the Inhambu firmware over its USB serial port.
#
#   ep4tx.py [--port /dev/ttyACM0] freq [HZ]       print or set the center frequency
#   ep4tx.py xtal [HZ]                             print or set the crystal calibration
#   ep4tx.py carrier SECONDS                       center carrier ('C'), for calibration
#   ep4tx.py tone {0,1,2,3} SECONDS                one fixed tone (-150/-50/+50/+150 Hz)
#   ep4tx.py pattern SYMBOLS [--repeat N]          e.g. pattern 0123 --repeat 100
#   ep4tx.py send FILE|-                           one transmission per line of C/0-3
#   ep4tx.py abort                                 stop the transmission in progress
#
# --freq HZ sends F<hz> before each transmission and transmits only after the
# firmware confirms that frequency. The firmware does not save it (it starts at
# 7,044,500 Hz), so this keeps every transmission where it is meant to be:
#   ep4tx.py --freq 7045500 send f.sym
#
# Real EP4 frames and bursts come from ep4v2 (one line each):
#   framer --grid GG56tv --from PY2SDR "test" | fec-enc | 4gfskmod --symbols > f.sym
#   burstgen --from PY2SDR --to PY2GN --grid GG56tv --sound --symbols > b.sym
#
# For each transmission it prints the symbol count, the time from sending the
# line to "TX end" next to the expected time, and the firmware's overrun count
# (250 us steps that came late; should be 0). Ctrl-C during a transmission
# sends the abort command and waits for "TX end".
import argparse
import sys
import time

import serial

MAX_SYMBOLS = 2048
SYMBOL_S = 0.010
LEAD_S = 0.020  # PTT_LEAD_MS
TAIL_S = 0.010  # PTT_TAIL_MS


class Tx:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.1)
        # Opening the port prints the banner; show it and drain it.
        for line in self.lines(0.5):
            print(line)

    def lines(self, quiet):
        """Yield lines until none arrives for `quiet` seconds."""
        last = time.monotonic()
        while time.monotonic() - last < quiet:
            raw = self.s.readline()
            if raw:
                last = time.monotonic()
                yield raw.decode(errors="replace").rstrip()

    def wait_for(self, prefix, timeout):
        """Return the first line starting with `prefix`, printing the others;
        None on timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            raw = self.s.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").rstrip()
            if line.startswith(prefix):
                return line
            print(line)
        return None

    def command(self, text):
        self.s.write((text + "\n").encode())
        for line in self.lines(0.3):
            print(line)

    def set_freq(self, hz):
        """Send F<hz>; True once the firmware reports that frequency."""
        self.s.write(("F%d\n" % hz).encode())
        line = self.wait_for("[", 2.0)
        if line is None or not line.startswith("[FREQ] %d Hz" % hz):
            print("ep4tx: frequency not set: %s" % line)
            return False
        print(line)
        return True

    def transmit(self, syms, freq=None):
        n = sum(1 for c in syms if c in "C0123")
        if n == 0 or n > MAX_SYMBOLS:
            print("ep4tx: %d symbols (1..%d)" % (n, MAX_SYMBOLS))
            return False
        if freq is not None and not self.set_freq(freq):
            return False
        t0 = time.monotonic()
        self.s.write((syms + "\n").encode())
        line = self.wait_for("[4GFSK] ", 2.0)
        if line is None or not line.startswith("[4GFSK] Accepted"):
            print("ep4tx: not accepted: %s" % line)
            return False
        expect = LEAD_S + n * SYMBOL_S + TAIL_S
        try:
            end = self.wait_for("[4GFSK] TX end", expect + 2.0)
        except KeyboardInterrupt:
            self.s.write(b"A\n")
            end = self.wait_for("[4GFSK] TX end", 2.0)
            print("ep4tx: aborted after %.2f s" % (time.monotonic() - t0))
            print(end)
            return False
        dt = time.monotonic() - t0
        if end is None:
            print("ep4tx: no TX end after %.2f s" % dt)
            return False
        print("%s  symbols %d  time %.3f s (expected %.3f)" % (end, n, dt, expect))
        return True


def main():
    ap = argparse.ArgumentParser(description="Inhambu test driver")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--freq", type=int,
                    help="center frequency in Hz, set before each transmission")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("freq")
    p.add_argument("hz", nargs="?")
    p = sub.add_parser("xtal")
    p.add_argument("hz", nargs="?")
    p = sub.add_parser("carrier")
    p.add_argument("seconds", type=float)
    p = sub.add_parser("tone")
    p.add_argument("tone", choices="0123")
    p.add_argument("seconds", type=float)
    p = sub.add_parser("pattern")
    p.add_argument("symbols")
    p.add_argument("--repeat", type=int, default=1)
    p = sub.add_parser("send")
    p.add_argument("file")
    sub.add_parser("abort")
    a = ap.parse_args()

    tx = Tx(a.port)
    if a.cmd == "freq":
        tx.command("F" + (a.hz or ""))
    elif a.cmd == "xtal":
        tx.command("X" + (a.hz or ""))
    elif a.cmd == "abort":
        tx.command("A")
    elif a.cmd == "carrier":
        tx.transmit("C" * round(a.seconds / SYMBOL_S), a.freq)
    elif a.cmd == "tone":
        tx.transmit(a.tone * round(a.seconds / SYMBOL_S), a.freq)
    elif a.cmd == "pattern":
        tx.transmit(a.symbols * a.repeat, a.freq)
    elif a.cmd == "send":
        f = sys.stdin if a.file == "-" else open(a.file)
        for line in f:
            line = line.strip()
            if line and not tx.transmit(line, a.freq):
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
