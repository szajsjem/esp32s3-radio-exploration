# Firmware

These are an overlay on [nomodem](https://github.com/jonathanmuller/nomodem), base commit
`c47d28d62d4e1b0a96826e987c8fd857d81acecb`. The apps use nomodem's components (`esp_sdr`, `lab_shell`, board
crystal correction) and its build layout.

| Path | What |
|---|---|
| `apps/chirp_corr` | **Receive only** (a link-time check refuses TX symbols). Gapless 16 MS/s I/Q stream to PSRAM, a 2^20-point FFT chirp correlator on one core, and the measurement shell used for every finding: `tone`, `shape`, `capscan`, `valsweep`, `i2cr/i2cw`, `vcof`, `lf`, `pn`, `bpow`, `pbus`, `selraw`, `hexd`, … (see findings.md §7) |
| `apps/chirp_tx` | Reference transmitter: up/down DAC chirps, `cw` tone bursts, PLL-stepped `pchirp`, and `ook` for a 433 MHz ASK module (GPIO 1 data, GPIO 2 enable). Limits built in: 2402–2480 MHz, weakest power step by default, ≤1 s bursts with 9× rest, 433 bursts ≤2 s at 10% duty |
| `components/bigfft` | Cache-aware four-step FFT and correlation for up to 2^20 complex int16 points in PSRAM, using the S3's PIE SIMD. `host/` has a PC reference build and checker |
| `components/esp_sdr/src/esp_sdr_rx_stream.c` | New file for nomodem's `esp_sdr`: the rotating three-bank RX stream with a GDMA sink |
| `nomodem.patch` | The changes to nomodem's existing `esp_sdr` files and `apps/lab_shell.c`. Adds TX streaming, the lock-free I2C write, the LO split, register limit 63, CW and PLL-chirp helpers, and up to 20 shell words |

## Build

ESP-IDF 6.1.1, ESP32-S3.

```sh
git clone https://github.com/jonathanmuller/nomodem && cd nomodem
git checkout c47d28d62d4e1b0a96826e987c8fd857d81acecb
git apply /path/to/esp32s3-radio-exploration/firmware/nomodem.patch
cp -r /path/to/esp32s3-radio-exploration/firmware/apps/* apps/
cp -r /path/to/esp32s3-radio-exploration/firmware/components/* components/
cd apps/chirp_corr && idf.py set-target esp32s3 && idf.py -p <PORT> build flash monitor
```

`chirp_corr` needs 8 MB of PSRAM. `chirp_tx` runs on 4 MB boards. Both shells run on the USB serial console
(prompt `lte>`).

Only transmit where you may. chirp_tx keeps to the 2.4 GHz ISM band at the weakest power step with short bursts. The
register commands in chirp_corr run in receive mode only, but avoid analog blocks 0x61 and 0x6D, 0x66 beyond reg 4, and
the low bits of the analog I2C master register 0x6000E024: a write there hung the master until reset.
