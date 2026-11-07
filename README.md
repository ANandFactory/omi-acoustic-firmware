# Omi CV1 Acoustic Test Firmware

Microphone quality validation firmware for the Omi CV1 nRF5340 wearable.
Tests noisefloor, tone detection (Goertzel SNR), mic RMS, and Opus→BLE audio streaming.

## Quick Start

```bash
# 1. Install NCS v2.9.0 (one-time)
# Follow: https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/installation.html
# Default location: ~/ncs/v2.9.0

# 2. Place BSP alongside this directory
#    (already done if you extracted the source archive)
ls ../omi-cv1-bsp/boards/omi   # should exist

# 3. Build
make build

# 4. Flash (connect J-Link to Omi board)
make flash

# 5. Run tests
make test

# Or do it all at once:
make all
```

If NCS is installed elsewhere:
```bash
make build NCS_DIR=/path/to/ncs/v2.9.0
```

## Prerequisites

| Tool | Version | Notes |
|------|---------|-------|
| **nRF Connect SDK** | **v2.9.0** | [Install guide](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/installation.html) |
| **Zephyr SDK** | **0.16.8** | [Download](https://github.com/zephyrproject-rtos/sdk-ng/releases/tag/v0.16.8) → extract → run `setup.sh` |
| west, cmake, ninja, dtc | any | Installed with NCS |
| python3 | 3.10+ | Required by NCS build system |
| **nRF Command Line Tools** | any | [Download](https://www.nordicsemi.com/Products/Development-tools/nrf-command-line-tools/download) (includes nrfjprog) |
| **J-Link** | **>= 8.80** | [Download](https://www.segger.com/downloads/jlink/) |
| Serial terminal | any | picocom (Linux/macOS), PuTTY (Windows) — set `UART_TERM=<name>` |

Run `make doctor` to verify your environment.

## Daily Workflow

```
  edit src/     →     make build     →     make flash     →     make test
     ↑                                                              │
     └──────────────── fix & iterate ───────────────────────────────┘
```

```bash
make build              # incremental ~10s, clean ~60s
make flash              # programs both APP + NET cores
make test               # runs noisefloor + tone + RMS, prints PASS/FAIL
make monitor            # interactive UART shell (manual commands)
make all                # build + flash + test in one shot
```

## Shell Commands

Connect via `make monitor` (230400 baud). Type `help` for all commands.

| Command | What it tests |
|---------|---------------|
| `acoustic noisefloor` | Ambient noise RMS (50-2000 = PASS, no stimulus needed) |
| `acoustic tone <freq>` | On-device Goertzel SNR at target frequency (default 1kHz, >= 3dB = PASS) |
| `acoustic rms` | Raw mic RMS in 100ms (100-20000 = alive) |
| `acoustic capture <s>` | Mic → Opus → BLE stream to host (needs BLE connection) |

## Test Output Format

```
RESULT|acoustic_noisefloor|P|63|50|2000|rms|2602|ambient
RESULT|acoustic_tone_1000|P|15|3|60|dB|3100|amp=1234_rms=456
RESULT|acoustic_rms|P|350|100|20000|rms|150|
```

Format: `RESULT|<test>|<P/F>|<value>|<min>|<max>|<unit>|<duration_ms>|<detail>`

## Windows / Cross-Platform Notes

UART auto-detect works on macOS and Linux. On Windows, set the port explicitly:

```bash
make test UART_DEV=COM3
make monitor UART_DEV=COM3 UART_TERM=putty
```

## Project Structure

```
omi-acoustic-firmware/      ← this repo (west manifest + app source)
├── west.yml                # pulls NCS v2.9.0 + omi-cv1-bsp
├── Makefile                # build / flash / test / monitor
├── CMakeLists.txt          # Zephyr project
├── prj.conf                # Kconfig (BLE, mic, Opus)
├── Kconfig                 # custom options
├── app.overlay             # UART 230400 baud
├── pm_static.yml           # partition map (no MCUboot)
├── sysbuild.conf           # MCUboot=n
├── sysbuild/
│   ├── ipc_radio.conf      # NET core BLE HCI config
│   └── mcuboot.conf        # MCUboot overlay
└── src/
    ├── main.c              # shell init, BLE setup
    └── acoustic_test.c     # noisefloor, tone, RMS, Opus capture
```

omi-acoustic/               ← workspace root
├── .west/                  # west metadata
├── app/                    ← this repo (you work here)
├── modules/
│   └── omi-cv1-bsp/       # board definition (auto-fetched)
├── nrf/                    # NCS v2.9.0 (auto-fetched)
├── zephyr/                 # Zephyr RTOS (auto-fetched)
├── bootloader/             # MCUboot (auto-fetched)
└── ...                     # other NCS modules
```

## Submitting Changes

```bash
# Make your changes, commit with git
git add -A && git commit -m "fix: describe your change"

# Submit patches via the CLI
omi-acoustic patch
```
