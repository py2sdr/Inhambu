# Inhambu

Version 1.00

An EP4 transmitter without a sound card. An RP2040 and an Si5351 make the four
EP4 tones directly at RF, and a host (Macuco, or the test driver here) sends
each transmission over USB serial as one line of tone symbols. The board keys
its own PTT pin.

The inhambu is a small Brazilian tinamou, a relative of the macuco.

Status: tested on the air on 40 m (December 2026). Telemetry frames at about
22 mW from an Si5351 were received 200 km away.

![Telemetry frames from PU2SWX at about 22 mW, received on 40 m](docs/onair-tlm.png)

## How it fits with Macuco

Inhambu only transmits. Macuco receives through a separate receiver: a radio,
or an SDR.

```
                         ┌──USB serial──> Inhambu (RP2040 + Si5351) ──RF──> PA, low-pass filter, antenna
                         │                       └──PTT pin──> T/R switch or PA
Macuco ──────────────────┤
                         │  a) radio:  audio <── sound card <── radio (USB)
                         │             dial  <── Hamlib (CAT)
                         │
                         └  b) SDR:    audio <── UDP <── SDR program (USB demodulator) <── SDR
```

With **Config → Transmit with: Inhambu**, Macuco sends Inhambu the frequency,
dial + 1500 Hz (where the receiver, in USB, hears the signal), then the frame or
burst as a line of symbols. The receiver is never keyed. See "Inhambu" in
Macuco's README.

**a) A radio.** Its audio goes to a sound card (Config → Audio input), and
Macuco reads and sets its dial over CAT (Config → Rig, a Hamlib model). Tested
this way on 40 m.

**b) An SDR (planned).** The SDR program demodulates USB around its dial
frequency and sends the audio to Macuco over UDP (Config → Audio input: UDP
audio, 48 kHz, 16-bit, mono; port 7355 by default; GQRX, for example, sends
this). How Macuco will get the SDR's dial frequency is still to be decided; it
will not use Hamlib. The SDR path has not been tested with Inhambu yet.

Either way the receiver sits next to a transmitter on its own frequency. The
PTT pin should switch the antenna over, or otherwise protect the receiver's
input, while Inhambu transmits.

## Hardware

| Part | Connection |
|---|---|
| Waveshare RP2040-Zero | USB to the host |
| Si5351A module, 25 MHz crystal | I2C0: SDA GP0, SCL GP1, 400 kHz |
| PTT | GP2, active high (`PTT_ACTIVE_HIGH`); fit a pull-down so it stays off while the RP2040 boots |
| RF | Si5351 CLK0, 8 mA drive |
| RF, inverted | Si5351 CLK1 = CLK0 inverted, for a push-pull PA (`CLK1_INVERTED`) |

The Si5351 output is a square wave: a low-pass filter for the band is needed
before any antenna. Both outputs sit low while RF is off.

## Modulation

The same waveform as libep4 (ep4v2), with the tones made at RF:

- 4-GFSK, 100 baud (10 ms symbols), tones at −150, −50, +50 and +150 Hz from
  the center (100 Hz spacing, h = 1), Gaussian frequency pulse BT = 1.0.
- The frequency changes in 40 steps of 250 µs per symbol. Each step is the
  weighted sum of the previous, current and next symbol, with weights from
  `tools/gen_weights.py`. They follow libep4's Gaussian filter within 0.056 Hz
  (rms 0.015 Hz).
- The Si5351 PLL changes frequency without a phase jump, so the signal is
  continuous-phase like libep4's.
- An EP4 frame is 1416 symbols (14.16 s), a ping or ACK burst 192 (1.92 s).
- The 99% occupied bandwidth is 391 Hz (±195 Hz), measured on libep4 frames.

## Frequency plan

- CLK0 = PLLA / D, with PLLA between 600 and 900 MHz. All the arithmetic is
  integer, in millihertz.
- For each center frequency the firmware picks a divider D for which the
  PLL's integer part (P1) is the same over ±160 Hz. Each step then rewrites
  only the fractional part (P2, three registers), about 120 µs of I2C at
  400 kHz.
- Resolution is about 0.25 Hz at 7 MHz.
- D is an even integer where possible (lowest jitter), otherwise D = n + j/157.
- The center must lie at least 200 Hz inside the edges of an HF amateur
  band.

## Build and flash

The firmware is built with PlatformIO Core (the `pio` command), for the board
`waveshare_rp2040_zero` with the Arduino-Pico core (earlephilhower), as set in
`platformio.ini`. Tested with PlatformIO Core 6.1.19 on Ubuntu 24.04.

### Setting up PlatformIO (once)

1. Install PlatformIO Core with its official installer. It goes into
   `~/.platformio/penv` and needs Python 3 with `venv` (on Debian/Ubuntu:
   `sudo apt install python3-venv`):

   ```bash
   curl -fsSL -o get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
   ```

   ```bash
   python3 get-platformio.py
   ```

2. Put `pio` on the PATH. Add this line to `~/.bashrc` and open a new terminal:

   ```bash
   export PATH="$PATH:$HOME/.platformio/penv/bin"
   ```

3. On Linux, let your user reach the board without root. PlatformIO's udev
   rules cover the RP2040 in its boot mode (for uploads), and the `dialout`
   group covers its serial port (for `ep4tx.py` and Macuco):

   ```bash
   curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
   ```

   ```bash
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```

   ```bash
   sudo usermod -a -G dialout $USER
   ```

   The group applies from the next login.

On Windows, install the PlatformIO IDE extension for VS Code, which includes
PlatformIO Core, or run the same installer with Python. No udev or group step is
needed there; the board appears as a `COM` port.

### Building

From this directory:

```bash
pio run
```

The first build downloads what `platformio.ini` asks for: the
`platform-raspberrypi` platform from GitHub (maxgerhardt), the Arduino-Pico
core and the ARM compiler. That takes a few hundred MB and needs network
access; later builds use the copies in `~/.platformio`. The firmware is written
to `.pio/build/waveshare_rp2040_zero/` (`firmware.uf2`, `firmware.elf`).

### Flashing

With the board on USB:

```bash
pio run -t upload
```

PlatformIO restarts a board that runs Arduino-Pico firmware into its boot mode
and copies the firmware. A new board, or one whose firmware does not answer,
needs boot mode by hand: hold the BOOT button while plugging in the USB cable.
The board then appears as a drive named `RPI-RP2`; run the upload again, or
copy `.pio/build/waveshare_rp2040_zero/firmware.uf2` to that drive.

After the upload the board restarts. On Linux its serial port is usually
`/dev/ttyACM0`, also listed under `/dev/serial/by-id/`. Check with:

```bash
python3 tools/ep4tx.py freq
```

It should print the banner, `Inhambu 1.00 (RP2040 EP4 GFSK) Transmitter Ready`,
and the frequency. The crystal calibration survives uploads (see below).

## Serial protocol

One command per line, ended by LF or CR. The baud rate is ignored (USB). The
board prints a banner (crystal and center frequency) when a program opens the
port.

| Line | Reply | Effect |
|---|---|---|
| `C0123…` | `[4GFSK] Accepted <n>`, later `[4GFSK] TX end (overruns <k>)` | one transmission: PTT on, 20 ms, RF on, the symbols, RF off, 10 ms, PTT off |
| `F` | `[FREQ] <hz> Hz (…)` | read the center frequency |
| `F<hz>` | `[FREQ] <hz> Hz (…)` or `[FREQ] Rejected: …` | set the center frequency (not saved) |
| `X` | `[XTAL] <hz> Hz` | read the crystal calibration |
| `X<hz>` | `[XTAL] <hz> Hz (saved)` | set the crystal calibration, saved to flash |
| `A` | `[4GFSK] Aborted`, then the transmission's `TX end` | stop the transmission: RF off at once |

- **Symbols:** `C` is the center frequency (the EP4 acquisition tone); `0` to
  `3` are the four tones, from low to high. At most 2048 symbols (20.48 s) per
  line. Other characters are ignored.
- **One `TX end` per accepted line.** `overruns` counts 250 µs steps that came
  late; it should be 0.
- **While transmitting,** every command but `A` gets `[4GFSK] Busy`.
- **The frequency is not saved.** After a restart it is 7,044,500 Hz, so a host
  sends `F` before every transmission and sends the symbols only after the
  `[FREQ]` reply. An `F` with the frequency already set changes nothing on the
  Si5351.
- The time from sending a line to `TX end` includes about 11 µs per character
  of USB transfer (16 ms for a frame) before keying. The keying itself is timed
  by the RP2040's timer.

## Test driver

`tools/ep4tx.py` (Python 3 and pyserial; on Debian/Ubuntu:
`sudo apt install python3-serial`) sends commands and transmissions and
prints the replies, the time to `TX end` and the overrun count. Ctrl-C during a
transmission sends `A`. Run these from this directory; real frames come from
the ep4v2 tools (`--symbols`):

```bash
python3 tools/ep4tx.py freq 7045500
```

```bash
../ep4v2/build/framer --grid GG56tv --from PY2SDR --to TEST "hello" | ../ep4v2/build/fec-enc | ../ep4v2/build/4gfskmod --symbols | python3 tools/ep4tx.py --freq 7045500 send -
```

```bash
../ep4v2/build/burstgen --from PY2SDR --to PY2GN --grid GG56tv --sound --symbols | python3 tools/ep4tx.py --freq 7045500 send -
```

Other commands: `carrier SECONDS`, `tone 0-3 SECONDS`, `pattern SYMBOLS
[--repeat N]`, `xtal [HZ]`, `abort`. `--port` sets the port (default
`/dev/ttyACM0`).

## Crystal calibration

The Si5351's crystal is never exactly 25 MHz. Calibrate once; the value stays
in flash.

1. Set the crystal to nominal: `ep4tx.py xtal 25000000`.
2. Set a center frequency: `ep4tx.py freq 7045500`.
3. Send a frame and measure the frequency offset with Macuco or a receiver.
4. New crystal = old crystal × (7,045,500 + offset) / 7,045,500.
   Set it with `ep4tx.py xtal <value>` and send another frame; the offset
   should now read near 0.

The frequency is not saved; after a restart it is 7,044,500 Hz.

## Files

- `src/main.cpp`: the firmware. Core 0 runs the USB serial port and the
  commands; core 1 runs the modulator, the I2C and the PTT, on a 250 µs timer.
- `tools/ep4tx.py`: the test driver.
- `tools/gen_weights.py`: the Gaussian step weights, and their check against
  libep4.
- `platformio.ini`.

## License

Inhambu is free software under the GNU General Public License, version 3 (see
`LICENSE`), as are ep4v2 and Macuco.

## Author

Edson Pereira, PY2SDR.
