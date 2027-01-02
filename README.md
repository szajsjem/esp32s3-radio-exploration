# ESP32-S3 radio exploration

A bench exploration of the ESP32-S3's 2.4 GHz radio used as a software-defined radio. It maps the analog
registers behind the RF PLL, LO, baseband filter, DAC→ADC loopback and sample-rate taps, and tests each claim
against a real received signal. It also checks what the chip can't do.

The detailed report, with every register table, method and number, is **[findings.md](findings.md)**. This page
summarises it.

![ESP32-S3 radio map](img/rf_lo_map.png)

## Setup

| Board | Firmware | Role |
|---|---|---|
| ESP32-S3R8 DevKit (8 MB PSRAM) | [`firmware/apps/chirp_corr`](firmware/apps/chirp_corr) | **Receive only.** Gapless 16 MS/s I/Q, a shell with register access and measurement commands, and a 2^20-point FFT correlator |
| Waveshare ESP32-S3-Matrix | [`firmware/apps/chirp_tx`](firmware/apps/chirp_tx) | In-band reference transmitter: DAC chirps, CW tone bursts, PLL-stepped chirps |
| 433.92 MHz ASK module | keyed by chirp_tx | Harmonics and crystal products as fixed external tones |

The firmware builds on [nomodem](https://github.com/jonathanmuller/nomodem)'s `esp_sdr` component, which in turn
builds on [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr). Register knowledge from
[eSpDR](https://github.com/h0m3us3r/eSpDR) was the starting point.

**Transmit limits used throughout:**
- The ESP radio transmitted only inside 2402–2480 MHz, at its weakest power step.
- Bursts were at most 1 s, followed by a rest of 9× the burst (chirp_tx enforces this).
- The 433 module was keyed in bursts of at most 2 s at 10% duty.
- Every register experiment ran on the receive-only board.
- Both boards sat in a shielded box for the over-the-air tests.

## What was found

### Tuning and the RF PLL ([§1–3](findings.md))
- **The VCO spans 2199–2842 MHz, and the receiver tunes 1832.5–2842 MHz** (the low part through a 5/6 divider). The
  vendor calibration uses only about 2214–2816 MHz of that. Forcing the 9-bit cap code and the extra-capacitor
  field in 0x62 r2 reaches the rest. Each edge was confirmed with an external tone.
- **The PLL "window" flag (0x62 r12[3:2]) is not a lock indicator.** Reception is perfect over ±13–17 MHz while
  it reads out of window, so every lock claim here was checked against a real tone.
- **Writing only the sigma-delta word (0x63 r3–r5) hops the LO exactly**, in 16–35 µs through the driver, 1.75 µs
  as a direct I2C master write. One cap code holds lock over roughly ±13 MHz, without the 1.15 ms cap search.
  f_pll = 30 MHz × (32 + W/65536), a step of 457.76 Hz.
- **Past the pull range the VCO doesn't wander.** It pins at the cap code's edge, and the loop cycle-slips at
  (f_target − f_VCO)/61.6. The result is a sawtooth FM comb, not a dead oscillator.
- **The loop speed is 0x62 r4[3:0]**, with r8 b6, r10[5:4] and r11 b5 as modifiers. The fastest combination
  (`r4=37 r8=40 r10=c0 r11=68`) settles in **1.70 µs** against the vendor's 3.85 µs, and costs ≤1.5 dB of phase
  noise. Cap calibration is controlled by r0 b7 and r0[3:0]. Every bit of 0x62/0x63 is classified (known, has an
  effect, no effect, or read-only).

![PLL loop settling](img/pll_loop.png)

### Chirps over the air ([§3](findings.md))
- **A chirp made by stepping the PLL works.** The DAC holds a constant word while core 0 rewrites the frequency word.
  At 400 kHz steps the PLL smooths the staircase into a ramp. After a measured correction profile, a 1.28 ms ±6 MHz
  sweep is as coherent as a DAC chirp (42.2 vs 42.8 dB dechirped).
- **The receiver's short "glitches" are internal, not RF:** about 0.6 µs of samples at −128−128j, every 150–300 ms.
  Blanking them removes their effect on a chirp sweep entirely.

![PLL-stepped chirp vs DAC chirp](img/chirp_compare.png)

### LO, baseband, loopback ([§4–4c](findings.md))
- **0x64/0x65:** the 5/6 divider (65:0 b4), bits that must stay set or clear, DC-only bits, and a noise/bias field
  (64:4). No sub-GHz divider was found in 0x62–0x66.
- **0x67 baseband:** RX enable (r2 b5), the I/Q low-pass codes (r4/r5), a DC trim (r36) and the loopback enable
  (r0 b6). All 456 bits were scanned three ways (noise, spectrum shape against a tone, DC).
- **The vendor's DAC→ADC loopback was rebuilt from the ROM and libphy.** It needs no TX power-up, and with it the FE
  tone generator (F × 39.0625 kHz) measures the RX low-pass directly. **Code 0, the boot value, filters nothing out
  to ±20 MHz**, so the 16 MS/s tap has no anti-alias filter at all.
- A bit scan of the digital front end found about 110 active bits (DC words, IQ correction, a 2 dB/step attenuator).
  The dump bus has no digital TX tap.

![RX low-pass response](img/rx_lpf.png)

### What the chip can't do ([§1, §4d, §5](findings.md))
- **No direct RF sampling.** No pbus power bit or LO bit bypasses the mixer. With the LO path off, only baseband
  noise remains and I/Q stay uncorrelated. Any direct path is ≥49 dB under the mixed one.
- **The LO can't be frozen at DC.** The LO-cut bits open the mixer switches, and the PLL-break bits leave the VCO
  free-running, still in quadrature. An overdriven divider never stalls.
- **No sub-GHz tuning,** and no 5 GHz reception through LO harmonics (≥25–30 dB under 2.4 GHz Wi-Fi).
  Sub-GHz transmitters are receivable only through *their own* harmonics: the 433 module was received at ×5 and
  ×6.
- **Only 80/40/16 MS/s taps exist.** DIV_ADC sticks but does nothing, and no hidden rate or filter register was
  found.

![Clocks and receive chain](img/radio_clocks.png)

### ESP8266 ([§4f](findings.md))
- **Same RF PLL registers as the S3** (0x62 VCO/cap/cal, 0x63 sigma-delta word); the calibration locks 2262–3012 MHz.
  No divided path and no 433 MHz response.
- The live I/Q sample sits at 0x60009830 and can be read by the CPU at 4.4–7 MS/s. A single-bit scan with the gain
  frozen through the pbus maps DC-offset, gain and RX-off bits.
- **Two writes hang the chip until a power cycle:** 0x68 h3 r0 = 3e and 0x6a h2 r4 = 1d.

## Repository layout

| Path | What |
|---|---|
| [`findings.md`](findings.md) | The full report: register tables with status marks, methods and measurements |
| [`img/`](img) | Figures as interactive HTML (hover tooltips, tables), with PNG previews |
| [`firmware/`](firmware) | The two ESP-IDF apps, the `bigfft` component and the patch to nomodem's `esp_sdr`. Build notes in [firmware/README.md](firmware/README.md) |
| [`scripts/`](scripts) | The host-side Python used for every scan and analysis. Index in [scripts/README.md](scripts/README.md) |

Raw captures and logs were not kept. The numbers in findings.md are the record.

## Related work
- [eSpDR](https://github.com/h0m3us3r/eSpDR): S3 radio registers, LO extension.
- [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr): raw I/Q on ESP32 chips, RX controls.
- [nomodem](https://github.com/jonathanmuller/nomodem): LTE on an ESP32-S3. Its `esp_sdr` is the base here.
- ESP32-C5 (dual-band) radio work, as of 2026-12-30:
  - [esp-open-radio](https://github.com/simantic-dev/esp-open-radio): the C5 analog block table and power bits; its synthesiser is not yet found.
  - [C5VRX](https://github.com/Twotoz/C5VRX): 5.8 GHz reception via MODEM_DIAG.

## License

AGPL-3.0, as the nomodem code it extends ([LICENSE](LICENSE)).
