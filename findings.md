# ESP32-S3 radio: measured findings

Measured on two boards between 2026-12-22 and 2026-12-29:

- **COM6:** ESP32-S3R8 DevKit running `firmware/apps/chirp_corr`. It only receives.
- **COM7:** Waveshare ESP32-S3-Matrix running `firmware/apps/chirp_tx`.

Unless a section says otherwise, the figures come from COM6, and other chips will differ somewhat, especially the VCO edges.

The findings come from two kinds of test:

- **Status-flag tests**, such as `capscan` and `valsweep`, read the PLL window flag. That flag is not a lock indicator (see §2).
- **Reception tests** check a real tone. Every statement about lock or reception below was checked against one.

The reference signals were:

- **433 module tones:** a 433.92 MHz ASK module on COM7 (GPIO 1 data, GPIO 2 enable) produces harmonics and spurs that land in the ESP's tuning range. They were sent in bursts of at most 2 s at 10% duty. The ones used are 2278.039 MHz (about 36 dB at a 2277 MHz tuning), 2233.559 MHz and 2246.039 MHz.
- **COM7 continuous tone:** `chirp_tx cw <offset_kHz> <ms>` sends a continuous tone from COM7's own ESP radio. The carrier plus offset must stay within 2402–2480 MHz, a burst is at most 1 s, a rest of 9× the burst is enforced, and it uses the weakest power step. With `cw 1500` it appears at +1550.8 kHz on COM6 at a 2450 MHz tuning, about 57 dB over the median bin. The extra 50.8 kHz is the 21 ppm crystal difference between the boards.

The 16 MS/s tap has no anti-alias filter. A tone appears at its offset from the LO **modulo 16 MHz**. Always check the aliases before naming a tone's RF frequency.

## Legend for the register tables

| Mark | Meaning |
|---|---|
| **✔** | Known. The function was measured, or comes from IDF or eSpDR source and was confirmed here. |
| **✱** | Has a measured effect, but what it does is unclear. |
| **?** | **Unknown.** Flipping it showed no effect in the tests listed. |
| **—** | Untested. |
| **RO** | Not writable: a write of the inverted value reads back unchanged (`rwtest`). |
| **DC** | Only moves the receiver's DC offset (I/Q mean, in ADC LSB); tone, image and noise unchanged. |

---

## 1. Tuning range

| Path | Low end, vendor tune + `vco_extend` | Low end, VCO forced to maximum capacitance | High end, vendor tune | High end, forced to minimum capacitance |
|---|---|---|---|---|
| Direct, PLL = LO | about 2216 MHz (lost at 2212) | **2200 MHz** (2200.5 confirmed with an external tone; 2199 with 0x62 r8 bit 6) | about 2814 MHz (cap 000, r2 87; the VCO stops at 2816) | **2841.5 MHz** (r2 80; 2842.2 with 0x62 r4 = 00) |
| 5/6 divider (0x65 r0 bit 4), PLL = 6/5 × LO | about 1848 MHz (lost at 1844) | **1833 MHz** (1834 confirmed with an external tone; 1832.5 with r8 bit 6) | up to the split; works to 2340 MHz (PLL 2808) | — |

So the VCO itself spans **2199–2842 MHz**, and the receiver can tune **1832.5–2842 MHz**. The vendor calibration covers only about 2214–2816 MHz of it. eSpDR's board reached 2781 MHz; ESPARGOS received to 2750 but not at 2850.

**A second chip runs lower** (ESP32-S3 with 8 MB PSRAM on an S3-CAM board, 2027-01-01, same `vcof` method):
- **VCO 2171.0–2826.0 MHz:** floor at cap 17f / r2 9f (rail 2171.2), top at cap 000 / r2 80 (rail 2826.0). That is 29 MHz lower at the bottom and 15.5 MHz lower at the top than COM6, so the receiver tunes about 1809–2826 MHz there.
- **Same register effects as COM6:** r2 97 raises the floor to 2184 MHz, r2 87 lowers the top to 2801 MHz, and 0x62 r8 bit 6 or r4 = 00 move the edges by less than 1 MHz.
- **External confirmation of the floor:** with the VCO held at 2171.2 and 2171.5 MHz, an SX1278's 5th harmonic (434.04 / 434.10 MHz × 5, 8 dBm) appears at the predicted offset, 9.5–15 dB over the median bin against about 2 dB with the carrier off. At 2170.7 and 2169 MHz neither the harmonic nor the comb is there.
- **Weaker comb:** on this board the comb reads only 10–20 dB near the top, so `vcoedge.py`'s 10 dB lock threshold misreads the sweep; `veana.py` (8 dB) gets it right.

How the edges were measured (`vcof`, §7):
- **Forcing:** tune with the vendor calibration near the edge, force the cap code and 0x62 r2, then move only the frequency word.
- **Lock reference:** an always-present comb of 8 MHz-spaced RF lines (40 MHz crystal harmonics) that lands at predictable offsets, folded mod 16 MHz.
- **Lock test:** locked means the comb sits where predicted at every step. When the loop can't follow, the comb stops moving or wanders.
- **Pinned frequency:** at the top, the VCO sits at its maximum, so the frozen comb gives that frequency directly (2841.4 MHz, or 2842.3 with r4 = 00).
- **External confirmation:** the 433 module's harmonics and products (carrier on vs off), at 1834/1838 MHz divided, 2201/2204 MHz direct and 2836/2840 MHz direct. They appear at the predicted offsets, 25–49 dB above the median bin, only with the carrier on. The vendor tune at 1834, 2204 and 2840 MHz receives nothing.

- `esp_sdr` uses the divided path below a **2250 MHz** split. Change it with `esp_sdr_set_lo_split` or the `losplit` command; 0 restores the default. The old 2210–2230 MHz gap is closed.
- **Low end:** the vendor floor comes from the VCO capacitor code (§3, 0x62) running out at 0x17f, with the extra-capacitor field (r2 bits 3:0) left at 7. Forcing the field to 0xf (r2 = 9f) adds about 14 MHz more.
- **Why `vco_extend` gets less:** the fallback in `esp_sdr` (on by default; `vcoext 0|1|2`) does set r2 bit 3. But it then picks the middle of the longest flag-in-window run of cap codes, and the flag lies (§2), so it lands on a smaller cap than 0x17f. Forcing cap 0x17f with r2 9f reaches the real floor.
- **High end:** the vendor stops at cap 000 with the field at 7 (r2 87). Clearing the field (r2 80) gains about 26 MHz.
- **Bias and loop bits:** none moves either end by more than about 1 MHz (§3).
- **Sub-GHz transmitters through their harmonics works.** The 433 module's carrier (433.9115 MHz) was received at its 5th harmonic, 2169.559 MHz (divided path, 49.5 dB over the median bin), and its 6th, 2603.47 MHz (direct, 38 dB). Both appeared only with the carrier on, and they moved exactly with a 4 MHz LO change (`h433.py`). Each harmonic carries ±400 kHz of the module's spurs, multiplied up. In range: 433.05–434.79 MHz × 5 = 2165–2174 MHz and × 6 = 2598–2609 MHz; 868 MHz × 3 = 2604–2606 MHz (× 2, 1736 MHz, is below the floor). FSK deviation scales by n and phase noise by n² (+14 dB at × 5). The module was centimetres away in the cage. Real devices keep harmonics at least about 40 dB below the carrier, so expect only short range. A clean source (SX1278, 2027-01-01) shows its 5th harmonic only weakly (6–11 dB at 2–8 dBm). Through the 2.4 GHz PCB antenna its fundamental does not get in through the +1/6 mixing response either, but with a 433 MHz antenna on the RF port it does, strongly (§4e).
- **Receiving at a multiple of the LO did not work for 5 GHz Wi-Fi.** The router was on channel 104 (5520 MHz, 40 MHz wide). The tests were `bpow 2000` (a gapless 16 MS/s power record in 4 µs blocks, bursts, and folding at the 102.4 ms beacon interval) at 2760 MHz (2 × LO) and at 1840 MHz with the VCO forced to maximum capacitance (3 × LO). Off-channel controls were at 2735 MHz and 1856 MHz. All of them look alike: only 4–8 µs, 26 dB internal glitches, no burst statistics, and fold z 2.1–2.9, the same as the 97.3 ms control fold. The same method at 2450 MHz finds busy 2.4 GHz Wi-Fi: over 1000 bursts, OFDM lag correlation 0.20–0.30 against 0.11–0.14 quiet, and the beacons fold to z 6.4 against 3.4 for the control. So any 5.5 GHz signal through the 2.4 GHz antenna, match and LNA plus the mixer's LO harmonic is at least about 25 dB under what the 2.4 GHz band gives here. A second run during phone↔LAN speedtests (`wloop.py`: 113 captures over 200 s, cycling 2760, 1840 and the two controls, with the ping time to the speedtest server as the load indicator) showed no difference between loaded and light periods at any tuning (|t| ≤ 1.3 for median, mean, 1 ms variability and time over +3 dB). That puts the harmonic-path signal below about −12 dB in 16 MHz, more than 30 dB under 2.4 GHz Wi-Fi received directly.
- **There is no sub-GHz path.** No divider was found in 0x65 or 0x64 (all values of each register), in 0x66 DIV_ADC, or in 0x62/0x63. No setting let 433.9 MHz reach the ADC unmixed. That would have shown as a tone at ±1911.5 kHz, and none ever appeared. ESPARGOS also received nothing at 1500–1800 MHz on any chip.

## 2. The PLL window flag (0x62 r12 bits 3:2) is not lock

- **Values:** 0 = in window, 1 = below, 2 = above. Stepping the cap code upward, the flag goes 1 → 0 → 2.
- **Near the floor:** it reads "below" from about 2226 MHz direct, and about 1852 MHz divided. Reception there is identical to an in-window tune.
- **Under one fixed cap code:** reception is perfect from 13 MHz below to 17 MHz above the calibration point, while the flag reads 2 or 1.
- **Lock checks:** use a real tone. The `tone`, `sdmjump` and `lostep` commands check reception directly. `vcof` uses the always-present 8 MHz crystal comb as the tone, so it needs no transmitter.

## 3. RF PLL registers (analog I2C, host 1)

### Block 0x62: VCO and calibration

The typical values below were read at 2300 MHz (the low cap band) and at 2450 MHz.

Addresses wrap at 32 in all of 0x62–0x65: registers 32–63 are the same as 0–31. Registers 13–31 of 0x62 read 00 and are not writable, so they don't exist.

The DC column lists the shift of the I/Q DC offset (in ADC LSB, baseline about 0.1 / −1.4, noise sd about 0.7 / 1.0) when the bit is flipped, from the DC scan (§4b).

| Reg | Typical | Bits | Status | Finding |
|---|---|---|---|---|
| 0 | a8 | 6 | ✔ (eSpDR) | Calibration restart: set bit 6, clear then set bit 5, clear bit 6. No static effect when flipped alone. |
| | | 5 | ✱ | Cleared: the window flag is stuck (all "below" at 2300, all "above" at 2450). This is part of the calibration control. |
| | | 7 | ✱ | Cap-search control. Cleared during an automatic calibration (r11 bit 6 clear, then the bit 6/5 restart), the search ends at cb, the code the vendor tune picks. Set (vendor a8), it ends at c8, 3 codes lower. Both receive. No window change when flipped alone. |
| | | 3:0 | ✱ | Cap-search control. Values 0, 1 and 2 end the search at c6, c7 and cc; every value from 3 to f ends at c8. No window change when flipped alone. |
| | | 4 | ? | No window change and no change in the calibration result. No step-response effect. |
| 1 | 41–cc | 7:0 | ✔ | VCO cap code bits 7:0. Flipping bit 7 moves DC −11 / −2, bit 6 −5.5 / −2.6: a different cap is a different LO leakage, as expected. |
| 2 | 97 (low) / 86–87 (high) | 4 | ✔ | Cap code bit 8. The 9-bit code is only distinct up to 0x17f; 0x180–0x1ff repeat 0x160–0x17f. DC +1.3 / +17 when flipped. |
| | | 3:0 | ✔ | Extra-capacitor field, active only while bit 7 is set. The vendor writes 7 (sometimes 6 at 2450 MHz, 86 instead of 87). How much each bit lowers the VCO edges: <br>• at maximum cap (0x17f, about 2.2 GHz): bit 0 about 1 MHz, bit 1 about 3, bit 2 about 6, bit 3 about 14; 0 → f is 26 MHz. <br>• at minimum cap (000, about 2.8 GHz): about 2, 6, 14 and 28 MHz; 0 → f is 52 MHz. <br>The locked window under one setting is about 27 MHz wide at the bottom and about 54 MHz at the top. |
| | | 7 | ✔ | Manual enable for the field. Cleared, bits 3:0 have no effect and the VCO behaves as with field 7 (the vendor value), at both edges. So r2 = 1f, 17, 10 and 18 all act like 97. |
| | | 6, 5 | ? | No effect on the window or on either VCO edge. |
| 3 | 7f | 5 | ✱ | Cleared (5f): the flag reads in-window for every code, **and reception dies**. A CW tone falls 39 dB (119.9 → 81 dB), the image rises to 0 dBc, the noise goes flat, and DC moves −18 / +32. So it is a VCO or PLL enable, not just a comparator switch. |
| | | 7, 6, 4–0 | ? | No window change, and no change in phase noise or step response. Setting all of them or clearing all of them moves neither VCO edge (within 1 MHz). |
| 4 | 3f | 3:0 | ✔ | **PLL loop speed** (step probe `lf`). Bits 2:0 are binary-weighted and speed the loop up; bit 3 halves the speed. Roughly, speed ∝ (bits 2:0 + 1) × (½ if bit 3 is set). Settling to within 5% of a 250 kHz step, by code: 7 → 2.5 µs, 6 → 2.9, 4 → 3.7, f (vendor) → 3.8, 3 → 4.1, 0 → 5.2, 8 → 7.6. The slow codes also show more frequency noise (`fn` 600–800 Hz against 400–450). See the figure `img/pll_loop.html`. Value 00 also raises both VCO edges by about 0.7–1 MHz (top 2842.2 instead of 2841.5); ff does nothing. |
| | | 7:4 | ? | No effect on the step response, the window or the calibration result. |
| 5 | = r1 | 7:0 | ✔ RO | Read-back of the cap code in r1. |
| 6 | 06 (2450) / 07 (2300) | 7:0 | ✱ RO | Status. Bit 0 follows the band. Writes are ignored, so the earlier "no effect" results for this register mean nothing. |
| 7 | 03 (high) / 07 (low) | 7:0 | ✔ RO | Status register. It reads 07 whatever is written (all 256 values tried). Bit 1 = calibration done (eSpDR). Bit 2 follows the band. |
| 8 | 00 | 6 | ✱ | Shifts the window by 2 codes and lowers both VCO edges by about 1 MHz (floor 2199, top 2838–2839). It also **speeds up the loop** at every r4 code: 3.8 → 3.2 µs at the vendor code, 2.5 → 2.1 µs at code 7. Probably a loop-filter element. It does not change the calibration result. |
| | | 7, 5–0 | ? | No window change, and no change in phase noise or step response. Setting all of them or clearing all of them moves neither VCO edge (within 1 MHz). |
| 9 | 02 | 7:0 | ? | No window change, and no change in phase noise or step response. Values 00 and ff move neither VCO edge by more than 1 MHz. |
| 10 | f0 | 5:4 | ✱ | Loop damping. Clearing them speeds the decay a little; bit 4 is the stronger. With the fast settings, c0 gives 1.70 µs against 1.83 µs at f0. |
| | | 7:6, 3:0 | ? | No window change. Bits 7:6 have a barely significant effect on the late part of the step response. Values 00 and ff move neither VCO edge by more than 1 MHz. |
| 11 | 48 | 6 | ✔ (eSpDR) | Manual cap mode. It is set after a tune; cleared, the flag always reads in-window. **Clear it before the r0 bit 6/5 restart to rerun the cap search.** With it set, the restart does nothing: a forced wrong code stays and reception stays dead. |
| | | 5 | ✱ | Lowers the overshoot (peak −0.07 of the normalised step) and lengthens the tail. Combined with the fast r4/r8 settings it helps: 68 instead of 48 is part of the fastest combination. |
| | | 7, 4–0 | ? | No window change, and no change in phase noise or step response. Setting all of them or clearing all of them moves neither VCO edge (within 1 MHz). |
| 12 | 00 | 3:2 | ✔ RO | Window flag (§2). |
| | | 7:4, 1:0 | RO | Read 0; not writable. |
| 13–31 | 00 | | — | Don't exist: read 00, not writable. |

### Block 0x63: frequency synthesiser (sigma-delta)

Only registers 0–5 are writable; 6–31 read 00 and ignore writes.

| Reg | Typical | Bits | Status | Finding |
|---|---|---|---|---|
| 0 | 17 | 4 | ✔ | Synthesiser run. Cleared, the PLL is held or stopped and reception dies. The vendor writes 07 before the word and 17 after (eSpDR's "load bracket"), but writing the word bytes alone takes effect. |
| | | 1 | ✱ | Must be 1. Cleared, reception dies. |
| | | 3 | ✱ | Must be 0. Set, reception dies. |
| | | 5 | ✱ | Set (37 instead of 17), the LO moves up by about one frequency-word LSB: the tone moves −460 to −480 Hz (12 repeats, burst drift removed). Maybe an SDM dither or offset bit. It does not affect the loop. |
| | | 7, 6, 2, 0 | ? | No effect, also none on the step response. All 256 values were tried at 2450 MHz with the CW tone: reception works exactly when bit 1 = 1, bit 3 = 0 and bit 4 = 1, i.e. the 32 values x2/x3/x6/x7 with bit 4 set (12, 13, 16, 17, 32, … f7). Every other value puts the PLL out of window and moves the tone away. |
| 1 | f3 | 1, 0 | ✱ | Must stay set. Clearing bit 0 (f2) makes the flag read "below" for every code at 1600–2200 MHz. Clearing bit 1 (f1) makes it read "above" for every code at 2400–3000 MHz. That fits a sigma-delta mode or reset control that breaks the loop; it is not a different division ratio. |
| | | 7:2 | ? | Bits 4–7 move the window edge by about ±1 code, which is noise. No change in phase noise or step response. Values ff and 03 move neither VCO edge. |
| 2 | 00 | 0 | ✱ | Set: the flag reads "above" for every code at 2400–3000 MHz, so the loop is broken. Value 03 does the same. |
| | | 7:1 | ? | No window change, and no change in phase noise or step response. Value fe moves neither VCO edge. |
| 3 / 4 / 5 | e.g. 31 aa aa | 7:0 | ✔ | Frequency word W, high/middle/low byte: f_pll = 30 MHz × (32 + W/65536), a step of 457.76 Hz. On the divided path the LO = 5/6 of that. |
| 6, 7 | 00 | 7:0 | — | Don't exist: read 00 and ignore writes. The earlier "no effect" results were writes that never landed. |

### Fast retune: writing only the frequency word

- **It is exact.** A +100 kHz step moved the tone 99.8–99.9 kHz, and ±30 kHz steps moved it 30.1 kHz.
- **The bracket is not needed.** All four write methods worked: high/middle/low bytes without the bracket, middle and low only, low only, or with the bracket.
- **Write cost through `esp_sdr_i2c_write`** is about 8 µs a byte:

  | Bytes written | Time |
  |---|---|
  | 1 | 16–21 µs |
  | 2 | about 18 µs |
  | 3 | 26–35 µs |
  | 3 with the bracket | 39–55 µs |

  eSpDR reports about 3 µs for one byte, so the lock overhead in this API could be trimmed.
- **Settling** happens within one 4–8 µs block, with no visible overshoot (CW reference, 8 µs blocks, ±0.6 kHz noise).
- **Pull range:**

  | Tuning | One cap code holds lock from | Fails at |
  |---|---|---|
  | 2277 MHz | 13 MHz below to 17 MHz above its calibration point | about 19–20 MHz away |
  | 2450 MHz (`vun.py`, 2026-12-29) | 20 MHz below to 15.0 MHz above | +15.5 MHz; below, the edge is at −22.2 MHz |

  So the frequency word alone can hop the LO about ±13 MHz without re-running the about 1.15 ms cap search.
- **Stream latency:** an SDM write from the stream sink takes effect about 400 µs (about 6400 samples) after the sink's position.

### Past the pull range: the VCO pins and the loop cycle-slips (`vun.py`, 2026-12-29)

What happens when the frequency asked for is outside the range one cap code can lock to?

**Method**
- `freq 2450` picks the cap code. Then only the SDM word is moved, by d = +10 to +40 MHz and −10 to −40 MHz.
- The reference is the COM7 CW at its tuning + 1.5 MHz: 2469.5 MHz for the upper side and 2431.5 MHz for the lower. In band, at gain 0.
- One 2^16 capture per 1 s burst.
- Locked means the tone sits at CW − (2450 + d).

**Results**

| | Upper side | Lower side |
|---|---|---|
| Locked up to | +15.0 MHz (gone at +15.5) | −20 MHz (gone at −25) |
| Where the VCO sits once lost | **2465.06 MHz**, the cap code's top | **2427.85 MHz**, its bottom |
| Mean frequency as d grows | Moves only about 0.2 MHz from d = 16 to 40 | Moves about 0.3 MHz from d = −25 to −40 |

- **The VCO keeps oscillating.** It neither stops nor wanders off: it parks at the edge of the cap code's range.
- **The loop keeps trying, so the line is a sawtooth-FM comb, not a clean tone.**
  - The frequency trace is periodic at **(f_target − f_VCO) / 61.6**: 17, 34, 52, 85, 165, 245 and 405 kHz for d = 15.5, 16, 18, 20, 25, 30 and 40 on the upper side; 53, 137 and 302 kHz for d = −25, −30 and −40. 61.6 = 2465 / 40, so this is the phase detector slipping one cycle of the 40 MHz reference per period.
  - Each slip kicks the VCO 0.3–0.8 MHz back toward the inside of its range: down on the upper side, up on the lower. Then it relaxes back to the edge.
  - Only 7–33% of the tone's power stays within ±2 kHz, against 99% when locked. The peak bin is 12–17 dB lower, and the spectrum shows sidebands at multiples of the slip rate.
- **Over time it is fairly steady.** Pinned at d = +25 for 2 minutes (7 bursts, each after a fresh `freq 2450`), the strongest line stayed within 4577–4606 kHz, a 29 kHz spread. The locked control at d = +10 stayed within 0.03 kHz.
- **The window flag reads the same either way:** 2 for every upper-side d, locked or not, and 1 for every lower-side d (§2).
- **Same at the absolute edges.** With the cap code forced to its minimum, the VCO froze at its maximum, 2841.4 MHz (`vcof`, §1).

### Chirps over the air, and the receiver's short glitches

Tested 2026-12-28, COM7 → COM6 at 2450 MHz, weakest power step, DAC amplitude 511. COM6 recorded gapless 16 MS/s captures (`stream 19|20 1 3`), dumped with `hexd`, and analysed on the PC. Figure: `img/pchirp.html`.

- **PLL-stepped chirp (`chirp_tx pchirp`).** The DAC holds a constant word, so the I/Q is pure CW, while a task on core 0 steps the frequency word on a timetable (a sawtooth, here 64 steps of 190.5 kHz over ±6 MHz).
  - The receiver FFT follows the staircase. Every level lands within a few kHz; per-level medians are within ±50 kHz, and the same pattern appears in both write modes, so it is probably on the receive side near DC.
  - **The word takes effect at once.** There is no intermediate frequency while the middle and low bytes go in one after the other.
  - **Settling** (averaged over 1600 steps, 0.5 µs blocks): the tone leaves the old level about 1 µs after the step appears, overshoots about 30% (+58 kHz at 2.5 µs) and is within ±20 kHz by about 4 µs. With all three bytes it is a little slower: +126 kHz overshoot, settled by 5–6 µs.
  - **Write cost** with the lock-free `esp_sdr_i2c_write_in_session` from core 0: 12.9 µs mean (20 µs max) for middle + low byte, 17.8 µs for three bytes, so about 6 µs a byte. The fastest sustainable step is about 17.5 µs; 15 µs steps fall behind the timetable. At 20 µs, about 4% of writes come 1–5 µs late.
  - The normal `esp_sdr_i2c_write` cannot be used during a TX session: the session holds the driver mutex from begin to end, and the first write from the other core waited 1.1 s.
  - **Bad steps:** 0.7–1.9% of clean 20 µs steps are off their level by more than 1/3 step. Nearly every step overlapping a 2.4 GHz packet is off.
  - **Whole sweeps** (1.28 ms, dechirped with the ideal staircase) give a 33 dB peak over the median bin; 25–29 dB with a 2.4 GHz packet in the sweep.
- **400 kHz step rate (`pchirp ... 4`, mode 4).** The analog I2C master at 0x6000E000 takes host-1 commands in +0x04: slave in bits 7:0, register in 15:8, data in 23:16, bit 24 = write, bit 25 = busy (read from a register dump around a ROM write, `i2cdiag`).
  - **Write times:** written directly, one byte takes 1.75 µs; the ROM call `rom_chip_i2c_writeReg` takes 3.6 µs, and the locked driver call about 6 µs.
  - **The bus clock is not in reach:** bits 24–27 of +0x24 (0x07000000) change nothing, and setting bit 0 hung the master until a reset. Don't try it again.
  - **How mode 4 works:** it writes the low byte on time and the next step's middle byte right after it (the middle byte latches with the low byte). It masks core 0's interrupts during the sweep, so it is capped at 200 ms.
  - **Speed:** ±6 MHz in 512 steps of 2.5 µs keeps the timetable. Each step averages 2.2 µs, and 20% of steps still start 1–31 µs late. 2.0 µs steps fall behind, so the limit is about 450 kHz.
  - **Smooth ramp:** at this rate the PLL turns the steps into a smooth ramp (settling about 4 µs is longer than a step).
  - **Coherence against an ideal linear ramp:** it matches the DAC chirp up to about 320 µs (35.5 against 36.2 dB), then falls back to 30 dB over the full 1.28 ms. Before the middle byte was written early, a 12.5 µs ripple (every 5th step was late) added to that.
  - **The remaining error is deterministic:** 7.7 kHz rms of slow curvature, −21 kHz after the 12 MHz wrap drifting to +9 kHz, against 2.2 kHz rms random. With that profile added to the reference (measured on the other sweeps), the full sweep reaches 42.2 dB against the DAC chirp's 42.8 dB. So the stepped chirp is fully coherent once calibrated; predistorting the word table should do the same at the transmitter.
  - The 20 µs staircase against a linear ramp stays at about 24 dB at any window length.
  - Figure: `img/chirp_compare.html`.
- **DAC chirps (`chirp_tx chirp`, up/down pair).**
  - Received and on the ideal track (STFT): 16 MHz in 512 µs, 64 µs and 16 µs halves, with 100%, 100% and 98–100% of windows on the track, and a response flat within ±1 dB over ±8 MHz.
  - Halves of 8 µs and 4 µs were not found at all. That was not investigated further.
  - The phase-step frequency estimator flattens at the band edges at this SNR; that is a bias of the estimator, not of the radio.
- **The receiver's short glitches are not RF.** One was caught in 393 ms of DMA captures at 2600 MHz: about 10 samples (0.6 µs) at exactly −128−128j (both channels at the packed minimum), then about 0.5 µs of decay. `bpow` sees about one every 150–300 ms (+20 to +28 dB in 4 µs blocks); its block size is why they looked 4–8 µs long.
  - **Effect,** measured by putting the captured glitch into clean chirp captures 80 times:
    - The single 20 µs step it lands in reads wrong in about 60% of cases.
    - A whole 1.28 ms sweep loses 1.8 dB (median; worst 5 dB).
  - **Blanking** removes the effect on the sweep entirely. The blanking used zeroes the samples where |I| or |Q| ≥ 120, from 2 samples before to 24 after. The hit steps then read wrong in 4–12 of 40 cases.
  - 2.4 GHz packets (60–450 µs, +15 to +18 dB) are a much larger problem at 2450 MHz than the glitches.
- **Timing trap:** COM6 has no tuning at boot. Captures taken before `freq` showed gated lines at ±6.88 and −8 MHz and no signal.

### Loop and phase noise

The two scans covered all 90 bit flips in §3 that keep the window. The flips in 0x62 r6 and 0x63 r6/r7 never landed, because those registers turned out not to be writable:

- **433 tone** (C/N₀ about 72 dB-Hz): frequency noise in 8 µs blocks about 3.3 kHz rms.
- **COM7 continuous tone:** measured with `pn` (Hann-windowed 2^16-point FFT, 244 Hz bins, dBc/Hz per offset band) and with `lostep`.

Combined phase noise of both ESP PLLs on the baseline:

| Offset | 1–3 kHz | 3–10 kHz | 10–30 kHz | 30 kHz – 1 MHz |
|---|---|---|---|---|
| dBc/Hz | about −76 | about −82 | about −86 | −86 to −87 (measurement floor) |

- **No bit reproducibly changed close-in phase noise (within about ±2 dB) or step size.** The `lostep` settling measurement was too coarse to see the loop bits; the step probe below found them.

### Loop settings: step probe and combination scans (2026-12-29)

The step probe `lf` (chirp_corr) works like this:

- Core 0, with interrupts masked, steps the receive SDM word by ±250 kHz every 32 µs during a 2^19-sample capture of the COM7 tone. It does about 958 steps a run with none late, and each write takes 3.8 µs.
- Each 64 µs period is phase-aligned to a template and folded coherently. The fold gives the LO frequency in 0.25 µs points.
- A damped-oscillation fit gives the settling time (to within 5% of the step), the decay rate and the ringing frequency.
- Registers are written before the capture and restored after it. Everything ran on COM6 only; COM7 stayed an unmodified reference.

What was scanned: all 72 free bits of 0x62 r0, r2[6:5], r3, r4, r8–r11 and 0x63 r0–r2:

1. Every single-register value of the free bits (1561 configurations).
2. 700 random 6-bit combinations.
3. Single flips with every other bit inverted.
4. The r4 nibble × r8 bit 6, then the best candidates × r10 × r11.
5. The best and vendor settings at 2410 and 2475 MHz.

Findings:

- **The loop speed is 0x62 r4 bits 3:0**, with r8 bit 6, r10 bits 5:4 and r11 bit 5 as smaller modifiers (§3). An additive per-bit model fitted to the 700 random combinations recovers exactly these bits. No combination showed an interaction beyond the nonlinear r4 field, and every combination still received the tone.
- **Vendor:** 46% overshoot at 1.1 µs, ringing at about 240 kHz, decay 0.9/µs, settled in 3.85 µs.
- **Fastest combination: r4=37 r8=40 r10=c0 r11=68**, settled in **1.70 µs** (2.3× faster), with a decay of 2.7/µs and ringing at 320 kHz. The band check agrees: 1.82 against 4.03 µs at 2410 MHz, and 1.75 against 3.73 µs at 2475 MHz. The slowest code, r4[3:0]=8, takes 7.6 µs.
- **Phase noise with a stronger tone.** COM7 sent at power step 12 instead of 0, still 2450 MHz in 1 s bursts. That gave a C/N₀ of 102 dB-Hz against 73 dB-Hz, and moved the floor 20 dB down. The combined noise of both PLLs then reads:
  - about −91 dBc/Hz flat from 10 to 400 kHz;
  - −94.8 dBc/Hz at 400–700 kHz;
  - −96.5 dBc/Hz at 0.7–1.2 MHz;
  - −99.5 dBc/Hz at 1.2–2 MHz.

  So the loop bandwidth is a few hundred kHz, not 100 kHz. The receive loop setting moves this by at most 1.5 dB, in the textbook way:

  | Setting | 100–200 kHz | 200–400 kHz | 400–700 kHz | 0.7–1.2 MHz |
  |---|---|---|---|---|
  | Vendor | −91.1 dBc/Hz | −91.1 | −94.8 | −96.5 |
  | Fastest | −91.6 | −91.2 | −93.6 | −95.9 |
  | r4 = 08 / 30 (slow) | −89.6 / −90.1 | −92.4 / −91.9 | −95.2 / −95.0 | −96.8 / −96.5 |

  The fast loop puts out slightly more noise past 400 kHz. The slow ones peak at 100–200 kHz. `fn`, the period-to-period frequency noise from the step probe, is no worse with the fast settings. This is the receive PLL only: COM7's loop stayed at the vendor setting.
- **The PLL-stepped TX chirp does not improve with a faster TX loop.** chirp_tx `pcloop 4 37 8 40 10 c0 11 68` sets the fastest values during a `pchirp` session: 400 kHz steps, ±6 MHz, 70 sweeps. Over 6 alternating captures each:
  - Error against a linear ramp: 53.9 kHz rms median, against 56.1 kHz.
  - Dechirped coherent gain over 1280 µs: 30.8 dB median, against 30.3 dB. That is within the run-to-run spread of about ±1 dB.

  A loop slower than the step rate follows a linear ramp with a constant lag, which costs nothing. The 50 kHz curvature found earlier is therefore not loop lag.
- **Cap calibration (the "SAR" search).** To rerun it: clear 0x62 r11 bit 6, do the r0 bit 6/5 restart, then read r5.
  - With every free bit at its vendor value, it lands on c8, against cb from the vendor tune.
  - Only r0 bit 7 (cleared → cb) and r0 bits 3:0 (0/1/2 → c6/c7/cc) change the result. No loop or bias bit does.
  - The plan C scan used a "recal" flag that kept r11 bit 6 set, so it never recalibrated; its recal results are not a calibration test.
- The loop-filter and charge-pump currents behind these fields are still not separable. The r4 field behaves like charge-pump current and r8 bit 6 like a loop-filter element, but that is an interpretation, not a measurement.
- **Episodic glitches:** about one capture in 25 is off regardless of settings. Either the tone drops 1.5–2 dB with the 10–100 kHz band 3 dB up, or a step comes out with about 14 kHz rms and moves −97.6 kHz instead of −99.8. Always repeat a flagged result.

### What the PLL registers probably are: circuit hypotheses and three tests (2026-12-31)

A die photo of the RF block (top metal and a lower layer, from a YouTube teardown video; not reproduced here) shows the usual parts of an LC-VCO receiver. Matched to the
measurements above, this is a guess at the circuit behind each register. Only the lines marked *tested* were checked
for this purpose. Scripts: `lockrange.py` (the `vcof` command with the vendor cap kept, SDM-only steps outward from
the calibration point, the crystal comb as the reference) and `pncp.py` (phase noise around a COM7 tone).

- **Die (interpretation).** The largest spiral, next to the pads, looks like the PA's output transformer. A
  figure-8 coil, typical of a VCO (outside fields cancel in it), sits mid-block. The smaller spirals are LNA
  matching or LO buffers. Four repeated lanes at one side fit the RX I/Q and TX I/Q baseband filters, matching
  0x67's four low-pass code registers (r4/r5 RX, r12–r15 TX). The PA's large finger array sits beside the VCO area.
- **Varactor range on one cap code (tested).** If the loop's control voltage drives a varactor across the LC tank,
  a fixed varactor ΔC moves the frequency by Δf ∝ f³. Measured lock range of the vendor-calibrated code:

  | Calibration | Cap code | Locked range | Width | Width × (2450/F)³ |
  |---|---|---|---|---|
  | 2250 MHz | 16d | −18 … +12 MHz | 30 MHz | 38.7 |
  | 2350 MHz | 117 | −19 … +14 | 33 | 37.4 |
  | 2450 MHz | 0cb | −22 … +16 | 38 | 38.0 |
  | 2550 MHz | 087 | −24 … +18 | 42 | 37.3 |
  | 2650 MHz | 04b | −28 … +20 | 48 | 37.9 |
  | 2750 MHz | 015 | −30 … +23 | 53 | 37.5 |
  | 2800 MHz | 001 | −41 … +14 (top: the VCO's 2814 MHz edge) | 55 | 36.8 |

  The scaled width is constant to ±1 MHz (1 MHz steps), and the down/up ratio stays about 1.4–1.5 (a varactor's
  curved C–V). So: one fixed varactor across the tank, ΔC/C ≈ 3 % at 2450 MHz, driven by the loop's control
  voltage between its rails. Past the edges the VCO parks with that voltage pinned (§ past the pull range).
- **0x62 r2[3:0] = a fixed binary capacitor bank on the tank (from §1/§3 data).** The field lowers the VCO by
  26 MHz (0 → f) at 2200 MHz and by 52 MHz at 2842 MHz: a ratio of 2.0 against (2842/2200)³ = 2.16 for a fixed
  capacitance. So it is tank capacitance (a band offset), not an I/Q phase-balance control. No bit of 0x64, 0x65
  or 0x67 changed the image (−30 to −41 dBc) without killing reception, so the I/Q balance is probably corrected
  digitally by the vendor calibration. The VCO runs at 1× the LO, so I and Q must come from a polyphase network or
  similar after it.
- **0x62 r8 bit 6 is not a second varactor (tested).** With it set the lock widths are the same (2250: 30 MHz,
  2450: 36, 2650: 48); at 2450 the window moves down 1–3 MHz. Together with the 1 MHz lower VCO edges and the faster
  loop, a better fit is a shift of the varactor's bias (its operating point on the C–V curve, where the gain is
  steeper), or a loop-filter element with a side effect on the tank. Not settled.
- **0x62 r4[3:0] = charge-pump current (fits, but not visible in phase noise; tested).** Loop speed ∝ (bits 2:0 + 1)
  with bit 3 halving it is what a binary current DAC with a ÷2 range bit gives (bandwidth ∝ I_cp · K_vco · R). The
  phase-noise test (COM7 CW at power step 8, C/N0 ~98 dB-Hz, 2^16 captures, captures hit by COM7's 25 ms playback
  step rejected: 5–7 of 9–10 kept) found codes 8 (slowest), f (vendor) and 7 (fastest) within 0.4 dB in every band
  from 3 to 700 kHz: −79.5, −89.1, −90.5, −90.4, −89.7, −92.4 dBc/Hz (3–10, 10–30, 30–100, 100–200, 200–400,
  400–700 kHz). The combined noise of the two boards is set by something the RX charge pump does not control
  (the transmitter's LO, or the crystal reference multiplied up), so this neither confirms nor refutes it.
- **Other fields, by elimination:** 0x62 r10[5:4] loop-filter resistor (damping), r11 bit 5 a loop-filter capacitor
  (overshoot vs tail), r3 bit 5 VCO core enable or bias, r0 / r11 bit 6 / r7 / r12 the cap-calibration state
  machine; 0x63 the digital sigma-delta; 0x64 r4[3:0] LO-buffer drive or mixer bias (−4 dB noise); 0x65 r0 bit 6 the
  LO path enable and bits 1/3 mixer leakage (DC) trims; 0x67 r36 a DC-offset DAC into the baseband amplifier and
  r46 bit 1 a DC-loop corner or low-frequency gain.
- **TX drift.** At power step 8 the transmitter's frequency falls ~45 Hz in the first 100 ms, faster than its die
  temperature sensor sees (measured with a CW burst while logging the internal temperature sensor). The PA's finger array beside the VCO
  makes direct heating of the tank the likely cause; the figure-8 coil argues against magnetic pulling.

## 4. RX LO blocks 0x64 / 0x65

All 256 values of each register were tried at 2450 MHz against the 433 comb, with the carrier on and off. 64:0, 64:1 and 64:3 were later swept the same way and rechecked 3 times. The DC entries come from the DC scan (§4b), and the CW checks from `shape` with the COM7 tone.

| Block:reg | Normal | Bits | Status | Finding |
|---|---|---|---|---|
| 65:0 | 63 | 4 | ✔ | 5/6 LO divider. |
| | | 2 | ✱ | Must be 0; setting it kills RX. |
| | | 5 | ✱ | Must be 1; clearing it kills RX. |
| | | 6 | ✱ | Must be 1; clearing it costs about 15 dB, and the tone is lost in the sweep. |
| | | 1, 3 | DC | Flipping bit 1 (61) moves DC −14 / +9 with tone, image and noise unchanged. Bit 3 (6b) does the same (−14 / +9); one of two CW runs also showed noise +3 dB below 2 MHz. |
| | | 7, 0 | ? | No effect on RX, the LO or DC. |
| | | 2, 4, 5, 6 | | Also move DC by −11 to −19 / +21 to +37, as expected from bits that kill RX or switch the divider. |
| 65:1 | 88 | 7:0 | ? | No value changes the LO, RX or DC. |
| 65:2 | 10 | 7:0 | ? | No value changes the LO, RX or DC. |
| 65:3–31 | 00 | | — | Don't exist: read 00, not writable. |
| 64:0, 64:1, 64:3 | 00 | 7:0 | ? | Writable, but no value has a reproducible effect on RX, noise or DC. 64:1 = f8 was flagged once and was clean on two rechecks. |
| 64:2 | 00 | 7:0 | RO | Not writable; reads 00. |
| 64:4 | 44 | 3:0 | ✱ | High values lower the noise floor by 4 dB or more: low nibble 0xd–0xf, e.g. 0e, 0f, 1e, 1f, 3e, 3f, 8c, ee, ef. Bit 3 has the most effect. It looks like a gain or bias field. No LO change. Single flips also move DC: bit 1 −4.8 / −1.5, bit 2 +2.3 / +8, bit 3 −12.5 / +0.9. |
| | | 7:4 | ? | No effect. |
| 64:5 | 12 | 1 | DC | Clearing it (10) moves DC −1.4 / +7.4 (CW check −2.8 / +8.7, tone and noise normal). |
| | | 7:2, 0 | ? | No effect. |
| 64:6 – 64:10 | 10 48 94 00 ff | 7:0 | ? | No reproducible effect on RX, noise or DC: scattered single-value dropouts were flukes on recheck. |
| 64:11–31 | 00 | | — | Don't exist: read 00, not writable. |

## 4b. Baseband block 0x67

0x67 answers on host 1 like 0x62–0x65 (`lpf 21` shows up in regs 4/5). Registers 0–56 are fully writable; 57–63 read 00 and ignore writes. Unlike 0x62–0x65 there is no wrap at 32.

Initial values at 2450 MHz (regs 4/5 read 00 at boot and 25 after `lpf -1`):

| Regs | Values |
|---|---|
| 0–15 | 00 00 26 f4 00 00 0d 0d 10 10 10 10 25 25 0d 0d |
| 16–31 | 10 10 10 10 19 19 13 13 1e 1e 1e 1e 23 19 13 13 |
| 32–56 | 1e 1e 1e 1e 48 08 90 90 48 08 90 90 88 88 90 90 88 88 90 90 11 11 00 00 ff |

Every one of the 456 single-bit flips was measured three ways, each repeated 3 times; only effects seen in at least 2 of 3 repeats count:

1. **Median noise** (`valsweep`).
2. **Spectrum shape** with the COM7 tone (`shape`, 8 × 4096-point spectra): tone level, image, and noise in bands 0.2–1, 1–2, 2–4, 4–6 and 6–7.5 MHz. Baseline: tone 119.7–121.0 dB, image −30 to −41 dBc.
3. **DC offset** without the tone (the DC scan below).

| Reg | Normal | Bit | Status | Finding |
|---|---|---|---|---|
| 0 | 00 | 6 | ✔ (ROM) | **DAC→ADC loopback enable.** `rom_loopback_mode_en(en)` writes this bit and then turns the FE TX and RX clocks on (§4c). Alone it does nothing, because the TX baseband is unpowered in receive mode. In the full loopback set-up, clearing it lets the TX signal reach the ADC another way: saturated, and with the image 22 dB above the tone. |
| 2 | 26 | 5 | ✔ | RX baseband enable. Every value with bit 5 clear loses the tone (−52 dB) and the noise drops about 10 dB; DC moves +35 / −37. The other bits of reg 2 have no effect at any value. Clearing it and setting it again in the loopback left a DC offset of about +67 LSB that clipped most samples for the rest of that loopback session. |
| 3 | f4 | 2 | ✱ (PHY) | The vendor clears it for the loopback calibration and restores it afterwards. No measured effect on the loopback tone. |
| 4 | 00 / 25 | 5:0 | ✔ (eSpDR) | I low-pass code. Bit 5 alone (00 → 20) lowers all noise bands about 3 dB. `lpf 0` → `lpf 63` lowers the median noise about 5.5 dB. Its response, measured through the loopback, is in §4c: **code 0, the boot value, filters nothing out to ±20 MHz**; code 0x3f has a steep edge at about 6.5 MHz. |
| 5 | 00 / 25 | 5:0 | ✔ (eSpDR) | Q low-pass code. Bits 4 and 5 lower the bands 1.6–3.2 dB. Set equal to reg 4 in the loopback sweeps. |
| 7 | 0d | 4 | ✱ | 0d → 1d raises the noise 1.5–2.1 dB in all bands. Probably part of a second filter or gain pair with reg 6 (both 0d), though no bit of reg 6 did anything. No effect in the loopback, so it acts before the point where the loopback signal enters. |
| 12–15 | 25 25 0d 0d | 5:0 | ? | Called the TX low-pass codes (eSpDR). In the loopback, regs 12/13 at 00, 10 and 3f and regs 14/15 at 00, 1f and 3f leave the response unchanged out to ±20 MHz. So the loopback taps the TX path after them, or they are wider than 20 MHz. |
| 36 | 48 | 0 | DC | 48 → 49 moves DC −18 / +44 (CW check −17 / +43). Tone, image and noise unchanged: a DC-offset trim. Works the same in the loopback (−12 / +31), so it sits after the loopback entry point. |
| | | 2 | DC | 48 → 4c moves DC +2 / −10 (CW check +3 / −12). One of two CW runs also had noise +3.7 dB below 2 MHz. |
| 46 | 90 | 1 | ✱ | 90 → 92 raises the noise 6.4 dB at 0.2–1 MHz, falling to 1.8 dB at 6–7.5 MHz. A low-frequency gain or bias, or a DC-loop corner. No effect in the loopback, so it acts before the loopback entry point. |
| everything else | | | ? | No effect on tone, image, noise shape or DC in receive mode, and none in the loopback either (§4c). |

The pairs of equal values (8–11, 20/21, 22/23, 24–27, 38/39, 44–51, 52/53) look like I/Q twins of per-gain-step settings. A single flip changes only one gain step, which may explain why most of them show nothing at the gain in use.

### DC scan

648 single-bit flips: 0x67 regs 0–56, 0x64 regs 0, 1, 3–10, 0x65 regs 0–2, 0x63 regs 1–2, and 0x62 regs 0–4 and 8–11. No tone was on. Baseline DC is I 0.11 (sd 0.70), Q −1.40 (sd 1.01), in ADC LSB; a shift counts at more than 4.2 / 6.1 LSB and in 2 of 3 repeats. Every bit that passed is listed in the tables above, marked DC or with its DC shift. The largest DC controls that leave reception alone are **67:36 bit 0** and **65:0 bits 1 and 3**.

## 4c. DAC→ADC loopback, the FE tone generator and the pbus (2026-12-29)

Found by disassembling the S3 ROM (`esp32s3_rev0_rom.elf` from `esp-rom-elfs`) and the PHY's RX IQ calibration in `libphy.a` (`set_rx_gain_param` → `set_rx_gain_cal_iq`). The vendor builds this loopback on every calibration. Everything here ran on COM6 with the PLL untouched. The RF stayed in receive mode: no `xpd_tx_on`, and no MAC TX forcing (the vendor sequence uses neither).

### The vendor's loopback sequence

| Step | What | Registers |
|---|---|---|
| 1 | pbus force mode | `rom_pbus_debugmode()`: FE 0x60006104 bit 0 = 1 |
| 2 | Receive settings into the pbus | `rom_pbus_xpd_rx_on(0)`: rows 4, 5 = 0, row 0 = 0x184, row 1 = 0x189 (column 1) |
| 3 | Loopback switch | 0x67 r3 bit 2 ← 0; **0x67 r0 bit 6 ← 1**; FE 0x60006110 bits 17:16 (TX clock) and 15:14 (RX clock) ← 3 |
| 4 | FE 0x6000607c | bit 27 set, bits 28 and 12 cleared (an IQ-correction setting: without it the image is 17 dB worse) |
| 5 | Loopback gain (`rom_set_loopback_gain`) | pbus row 4 = 0x7f, row 5 = gain (3f 1f 0f 07 03 01 00), row 0 = 0x104 (bit 7 cleared), row 1 = 0x1f9 (bits 4–6 set), row 1 column 2 = 0x80 + (00 20 28 2c 2e) |
| 6 | Test tone | FE tone generator: enabled, amplitude code 24 |
| 7 | Measurement | FE IQ estimator over 1023 samples: 0x6000615c / 60 / 64 |
| 8 | Undo | `rom_loopback_mode_en(0)`, `rom_pbus_xpd_rx_on(0)`, `rom_pbus_workmode()` |

`rom_pbus_force_test(row, col, val)` writes FE 0x60006104 = row << 2 | col << 15 | val << 6 | bit 1 (strobe), then waits for 0x60006110 bit 31 to clear. Forced values only apply with bit 0 (debug mode) set. `rom_pbus_rd` reads the per-mode table, not the forced value, so a forced write does not read back.

**The FE tone generator** (`start_tx_tone_step(en1, f1, amp1, en2, f2, amp2)`) needs no dump engine, so it runs during an ADC capture:

| FE register | Bits | Meaning |
|---|---|---|
| 0x60006040 (tone 1), 0x60006044 (tone 2) | 25:18 | Enable |
| | 17:10 | Amplitude, written negated (the vendor writes −24) |
| | 9:0 | Frequency. A signed 10-bit field, or 12-bit with bit 29 of 0x60006040 set (the boot state); the 2 low bits then go in 0x60006050 bits 1:0 (tone 1) and 3:2 (tone 2). |
| 0x60006000 | 26 | Cleared while a tone runs |
| 0x600061e4 | 10 | Set while a tone runs |

Measured: **f = F × 160 MHz / 4096 = F × 39.06 kHz.** F = 0x40 gives 2.50 MHz, and F = 0x80 gives 5.00 MHz.

### What each step does (`lbk4.py`)

Tone at 2.5 MHz, gains row 5 = 0 and row 1 column 2 = 0x80. With everything on, the tone is 67 dB over the median bin, with the image at 26 dB and no clipping. Dropping one element at a time:

| Dropped | Tone | Meaning |
|---|---|---|
| FE 0x60006110 TX clock | 1 dB (gone) | The tone generator / DAC needs it |
| pbus row 1 = 0x1f9 | 1 dB (gone) | TX baseband / DAC power |
| pbus row 4 = 0x7f | 33 dB | Loopback path enable or gain |
| 0x67 r0 bit 6 | 57 dB, 100% clipped, image 80 dB | The signal arrives another way, probably through the RF chain |
| FE 607c bits | 67 dB, image 43 dB | IQ correction |
| 0x67 r3 bit 2, pbus row 0 bit 7 | unchanged | — |

**Gains:** row 5 at 0x3f, 0x0f or 0x03 saturates the ADC. Only row 5 = 0 with row 1 column 2 = 0x80 is clean. Higher row 1 column 2 codes saturate even at row 5 = 0, or pin the ADC at +127 +127.

**Reception in loopback mode,** with the COM7 CW at +1.55 MHz:

| State | CW level |
|---|---|
| Work mode (normal) | 33.4 dB |
| pbus debug mode + `xpd_rx_on` | 17.4 dB (the vendor's forced receive gains cost 16 dB) |
| + pbus row 1 = 0x1f9 alone | 3.9 dB |
| + all loopback elements | 16.2 dB |

So **the loopback does not stop reception**: it adds the DAC signal to it. The bits that kill reception in the receive-only scans (0x62 r3 bit 5, the 0x63 r0 bits, 0x67 r2 bit 5) are PLL and RX enables, not loopback switches. Nothing showed that the loopback radiates. That could not be checked over the air, because COM7 has no receive firmware. Any leak would sit at the LO, 2450 MHz, ± the tone.

### RX low-pass response through the loopback (`lbk6.py`)

- **Method:** tone stepped from −20 to +20 MHz in 625 kHz steps, 16 MS/s capture. Tones above 8 MHz are read at their alias: the 80→16 MS/s decimation has no digital filter.
- **Code 0 (the boot value)** is flat within 2 dB from 0.6 to 20 MHz. The figures below are relative to it.
- **Same response on both sides of the LO:** the + and − sides agree within 1 dB.
- **Regs 4 and 5 were set equal.**
- **Figure:** `img/rx_lpf.html` (codes 00, 18, 28, 30, 3e, with a table of every code).

| Code (r4 = r5) | −3 dB | −10 dB | −20 dB | −30 dB | −40 dB | At 8.75 MHz |
|---|---|---|---|---|---|---|
| 00, 08 | > 20 MHz | | | | | 0 dB |
| 10 | 18.1 | > 20 | | | | 0 |
| 18 | 14.4 | 16.3 | 18.8 | > 20 | | 0 |
| 20 | 11.9 | 13.1 | 15.6 | 18.1 | > 20 | 0 |
| 28 | 10.0 | 11.3 | 13.1 | 15.6 | 18.8 | 0 |
| 2e | 9.4 | 10.0 | 11.9 | 13.8 | 16.9 | −2.4 |
| 30 | 8.8 | 10.0 | 11.3 | 13.1 | 16.3 | −4.5 |
| 34 | 8.1 | 9.4 | 10.6 | 12.5 | 15.0 | −9.0 |
| 38 | 8.1 | 8.8 | 10.0 | 11.9 | 13.8 | −13.3 |
| 3c | 7.5 | 8.1 | 9.4 | 11.3 | 13.1 | −17.2 |
| 3e | 7.5 | 8.1 | 9.4 | 10.6 | 12.5 | −19.2 |

The frequencies are the first 625 kHz step past each level. Notes:

- **No anti-alias filtering at boot:** the chain runs at code 0, which explains the aliasing seen everywhere in this document.
- **Code 0x3e/0x3f** puts a steep edge just above 7.5 MHz, about 19 dB down at 8.75 MHz. That is a usable anti-alias filter for the 16 MS/s tap. Above code 0x10 the corner falls smoothly with the code.
- **TX low-pass regs 12–15** change nothing (§4b).

### Can the dump selector tap the TX side digitally? (`lbk9`–`lbk12`)

No, as far as tested.

- **Bus survey (`selprobe 0`):** run in four states: idle receive, loopback with tone, tone without the analog loopback, and loopback without tone. With the TX clock and tone on, selector indices 3, 5, 6, 7 and 11–14 start toggling (constants when idle), and 8 and 9 change constant value. This happens with or without the analog loopback, so it is digital.
- **Those bytes are not samples.** Their bits carry the 5 MHz tone at most 5 dB above noise. They change in bursts: a few values, tens of events, and runs of about 220 words. They look like TX-side status or state.
- **Selector index 4 is an exact copy of Q >> 4** (Q bits 9:4), so the selector indices are not byte-aligned with the 10-bit I/Q.
- **Dump registers re-poked with TX running:** every bit of 0x60033d00–0x60033dfc was flipped with the tone on (`pokeprobe`, filtered for real changes in rate, unwritten words or I/Q statistics). Only DUMP_CONFIG mattered.
- **DUMP_CONFIG bit 24** (the only writable bit of its 5th field) turns the dump into a **change-triggered event trace.** A word is written only when the traced value changes:
  - Byte 3 behaves like a coarse timestamp.
  - The low bytes step through a fixed 13-state cycle, the same for a 625 kHz and a 5 MHz tone.
  - About 1.05 M events/s with the tone generator running; 14 events in 2 ms without it.
  - Not a filtered or decimated sample tap.

### FE bit scan with the loopback tone (`lbk8.py`)

Answers part of "test the ADC and filter registers that are left": the digital front end between the ADC and the dump bus.

**Method**
- Every bit of FE 0x60006000–0x600061fc was flipped once; the block repeats at +0x200, so this covers all of it. 0x104 (the pbus command register) was skipped.
- 4064 flips (127 words × 32 bits), no hangs.
- The signal was the loopback tone at 5 MHz (F = 0x80), 16384 samples per flip.
- A baseline was taken every 32 flips, 128 in all. Baseline tone 109.3 ± 0.01 dB, image 19.4 ± 0.7, median bin 46.4 ± 0.1, DC I −1.1 ± 0.5, DC Q 11.8 ± 0.6 LSB, no clipping.
- A flip counts if it moves a measure well outside the baseline spread (`an7.py`).
- **Caveat:** the tone set-up rewrites the tone fields of 0x040 / 0x044 before every capture, so most of those two words was not really tested.

**Result:** about 110 of the 4064 bits do anything, in 13 words. Shifts are relative to the baseline: tone, image and median in dB, DC in LSB.

| FE offset | Bits | Effect | Reading |
|---|---|---|---|
| 0x044 | 18 | DC I +119, DC Q +20, clipping | Tone 2 enable. Tone 2's frequency field is 0, so it adds DC |
| 0x058 | 0 | Samples pinned (median −63, all clipped) | Output forced or limiter. Unknown |
| 0x06c | 6–9 | DC I −9, −20, −35, +82; image up to +24, median up to +14 | DC I field, bit 9 = sign. Unlike 0x070 / 0x078 it also raises the noise, so it probably acts before the ADC |
| | 15–19 | DC Q −11, −21, −44, +81; image up to +38 | Same field for Q |
| | 23 | Tone gone (−55) | TX-side enable |
| 0x070 | 4–9 | DC I +6.6, +11, +22, +43, +78, −118 | **6-bit signed DC I offset, about 6.8 LSB per step.** Pure: tone and noise unchanged until it clips |
| | 15–19 | DC Q +10, +22, +41, +72, −127 | Same for Q (bit 19 = sign; bit 14 below the threshold) |
| | 20 | Image +14 | IQ correction |
| | 28 | Tone −17, image +68, median −21, clipping | Unknown |
| | 30 | Tone gone (−55) | TX-side enable |
| 0x074 | 2–8 | Median +2.3, +3.3, +6.7, +10, +14, +19, +19; DC I from bit 5 up | A noise / DC-loop field: raises the noise floor up to 19 dB. Unknown |
| | 12–17 | DC Q −16 to +78, image up to +39 | Same kind of field for Q |
| 0x078 | 3–10 | DC I +7.5, −13, −28, +54, −92, ±127 | **8-bit DC I offset.** The mixed signs follow the bits already set in the word |
| | 14–21 | DC Q +6, −13, −27, +49, −93, ±138 | Same for Q |
| | 23, 24, 25, 28, 29, 30 | Tone −18, −18, −36, −28, −28, −23; image +41 | A balance or mixing field: one channel weakened, so the image grows |
| | 26 | Median +20, tone +3, some clipping | Unknown |
| 0x07c | 3, 4, 7–13, 17–20, 24–27, 29 | Image +8 to +25 dB only | **IQ-correction coefficients.** Same word as the vendor's loopback bits 12/27/28 |
| 0x088 | 11–14 | Tone +2.0, +3.8, +5.2, +5.7 (the last ones clip) | A gain field |
| | 15 | Tone −33 | Its sign or switch bit |
| | 19–22 | Tone −2.0, −4.0, −8.0, −16.0; median −1.9 to −12 | **Digital RX attenuation, 2 dB per LSB, 0–30 dB.** Tone and noise drop together, so it is digital |
| | 23 | Median +19, tone +6, all clipped | Its sign or overflow bit |
| 0x08c | 25, 27 | Tone gone (−55) | TX-side enables |
| | 26 | Capture all zero | RX data path off |
| 0x0c0 | 0, 2 | Capture all zero | RX data path enables |
| 0x110 | 14 | Capture all zero | RX clock (bits 15:14, set by `rom_set_rxclk_en`) |
| | 16, 17 | Tone gone (−55) | TX clock (bits 17:16, `rom_set_txclk_en`) |
| 0x040 bit 4, 0x14c bit 11, 0x158 bit 2 | | Median ±2 to ±4 dB only | Marginal |

**Notes**
- The 0x070 and 0x078 fields shift DC without touching the noise floor, so they act after the ADC. They are the digital DC correction, like the analog DC trims in 0x67 r36 and 0x65 r0.
- 0x088 bits 19–22 give a clean 2 dB-step digital attenuator. It helps when a strong signal clips the samples, but the ADC itself still clips first.
- Not found: a sample-rate, decimation or filter control. Apart from the fields above, no FE bit changed the 5 MHz tone's level or the noise floor, as a digital low-pass would. The six "tone gone" bits leave the noise unchanged. They were read as TX enables, but the scan did not check whether the tone reappears at another frequency.

### 0x67 bit scan with the loopback tone (`lbk7.py`)

**Method**
- Every bit of 0x67 regs 0–56 was flipped once in the loopback, except r0 bit 6 (the loopback switch itself) and r2 bit 5 (the RX enable, which leaves a lasting DC offset). That is 454 flips.
- Each register's live value was read just before its flip.
- The signal was two loopback tones, at 5 MHz and 7.5 MHz, plus the 10 MHz second harmonic.
- 39 baselines: 5 MHz tone 109.2 ± 0.01 dB, image 18.5 ± 0.4, median bin 46.6 ± 0.1, DC −1.2 / +11.8 LSB. The baseline never drifted far enough to need a rebuild.
- The first run is void: it restored registers to their pre-loopback values, which switched the loopback off.

**Result: only two registers do anything.**

| Reg | Bits | Effect |
|---|---|---|
| 4 / 5 | 4 / 5 (I), 3 / 4 / 5 (Q) | Tones ±0.5 to ±2 dB, the 10 MHz harmonic up to +10 dB: the RX low-pass codes, as expected. The live codes were not logged, so the direction of each step is not interpreted. |
| 36 | 0, 2 | DC −12 / +31 and +2 / −7: the same DC trim as in receive mode |

**What this shows**
- **Where the loopback enters.** It goes in ahead of the RX low-pass and the r36 DC trim. Every other 0x67 bit that mattered in receive mode acts upstream of that point: r2 bit 5 (RX enable, skipped here), r7 bit 4 and r46 bit 1 (noise). That means the LNA, mixer or TIA side.
- **TX side.** Nothing in 0x67, including the "TX low-pass" regs 12–15, changes the DAC tone. Either the TX baseband settings live elsewhere (pbus rows 1/4/5, FE), or the loopback taps the DAC before them.
- **Nothing left untested in 0x67:** the remaining ~440 bits do nothing measurable either in receive mode or in the loopback. They may still matter in TX mode, which was not tested (the ESP radio stays receive-only here).

## 4d. Is there a direct RF path to the ADC? (`mix.py`, 2026-12-29)

No. Nothing found bypasses the mixer.

**Idea:** with the mixer off or bypassed, the RF would reach the ADC unmixed. Both I and Q would then carry the same real signal, so I = Q, the spectrum would be mirror-symmetric, and each carrier would alias predictably:
- The 80 MS/s ADC, then the unfiltered drop to 16 MS/s, puts the COM7 CW (2451.554 MHz) at **±3.554 MHz**.
- The same puts the 433 module's carrier (433.92 MHz) at **±1.92 MHz**.

**Method**
- COM6 receive-only at 2450 MHz.
- Per state, three captures: during a COM7 CW burst (2451.5 MHz, gain 0, 1 s), quiet, and during an 800 ms 433 MHz carrier.
- Measured: the normally mixed CW at +1.554 MHz, both alias lines, noise, DC, and the I/Q correlation coefficient.

**Where the RX power bits are:** disassembling `rom_pbus_xpd_rx_on` / `_rx_off` / `_tx_on` / `rom_pbus_set_rxgain` shows that pbus column 1 of rows 0 and 1 holds the power-up bits:

| Mode | Row 0, col 1 | Row 1, col 1 | Also set |
|---|---|---|---|
| RX on | 0x184 | 0x189 | rows 4, 5 = 0; row 1 col 2 = RX gain |
| RX off | 0 | 0 | row 1 col 2 = 0 |
| TX on | 0x001 | 0x07c | row 4 = 0x7f, row 5 = TX gain |
| Loopback | 0x104 | 0x1f9 | row 4 = 0x7f |

`rom_pbus_set_rxgain(g)` puts the RX gain into row 1 col 2 (bit-swizzled) and row 0 col 1 = 0x180 | g >> 8. Rows 2 and 3 hold the DC-offset words (`rom_pbus_set_dco`).

**Results.** The CW, normally mixed, is 47 dB over the median bin in work mode and 27 dB in pbus debug mode (forced vendor gains). Quiet noise sd is 4.4 / 4.6 LSB in work mode.

| State | Normal CW line | Quiet noise sd (I / Q) | I/Q correlation | Direct-alias CW or 433 line |
|---|---|---|---|---|
| Work mode | 47.2 dB | 4.4 / 4.6 | +0.09 | none |
| 65:0 bit 5 cleared (LO path) | gone | 1.2 / 1.1, large DC | +0.01 | none |
| 65:0 bit 2 set | gone | 1.2 / 1.3, large DC | 0.00 | none |
| 62:3 bit 5 cleared (PLL) | gone | 3.9 / 3.5 (RF noise still mixed in: the VCO still runs, off frequency) | −0.03 | none |
| pbus debug + `xpd_rx_on` | 26.8 dB | 1.3 / 1.2 | 0.00 | none |
| Row 0 = 0x104 (bit 7 off) | 26.0 | 1.3 / 1.3 | 0.00 | none |
| Row 0 = 0x180 (bit 2 off) | 23.2 | 1.7 / 1.3 | −0.01 | none |
| Row 0 = 0x084 (bit 8 off), or row 0 = 0 | gone | 1.3 / 1.2, large DC | −0.13 / −0.16 | none |
| Row 1 = 0x089 (bit 8 off) | 28.9 | 1.0 / 0.9, large DC | +0.01 | none |
| Row 1 = 0x109, 0x181 or 0x188 (bit 7, 3 or 0 off), or row 1 = 0 | ADC output stuck (sd 0) | — | — | — |

"none" means no line at ±3.554 MHz (CW) or ±1.92 MHz (433) stands above the 5–12 dB of the noise maxima, with the carrier on or off.

**What the bits do**
- **Row 0 bit 8** powers the RF front end (LNA and/or mixer).
- **Row 0 bit 2** is worth about 3.6 dB of gain. **Row 0 bit 7** does nothing measurable.
- **Row 1 bits 7, 3 and 0** power the baseband or ADC: without any of them the samples freeze.
- **Row 1 bit 8** only moves DC.

**Conclusions**
- **With the LO path off, RF and baseband are isolated.** The RF noise disappears from the samples: sd 4.4 → 1.2, so what is left is baseband and ADC noise. I and Q stay uncorrelated, |r| ≤ 0.16, nowhere near I = Q.
- **The direct path, if it exists, is at least about 49 dB under the mixed one.** In the same FFT units, the mixed CW is at 104 dB in work mode. With the LO off, nothing at the alias rises above about 55 dB.
- **Why it can't work anyway:** the RF port is matched for 2.4 GHz. The baseband after the mixer is a TIA and low-pass with tens of MHz of bandwidth (§4c). So even a closed switch would pass only DC to tens of MHz, not 433 MHz or 2.4 GHz.
- **Same as the earlier sweep:** every value of 0x64 / 0x65 also failed to show 433.9 MHz unmixed (§1).
- **To capture tens of MHz directly, use an external ADC:** the ESP's RF ADC has no input of its own.

### Can the LO be stopped at DC, leaving the mixer switches on? (`mix2.py`)

**Expected signature if it could:** a passive mixer with a stuck LO is a closed switch. The LNA's noise would still reach baseband, unmixed and therefore without quadrature. I and Q would come out correlated or one-sided, the noise would be shaped by the LNA's tuned load, and any detection would be envelope (IM2) pickup.

**Method**
- The same three captures per state as above, except the 433 module is square-keyed at 25 kHz (800 ms bursts), so envelope pickup would show as 25, 75 and 125 kHz lines in I and in Q.
- States: each LO- or PLL-breaking bit. Also the 5/6 divider path pushed past its range (`losplit 2900`, then `freq` 2300–2400, which puts the PLL at 2760–2880 MHz), to see whether an overdriven divider stalls.

| State | Quiet sd I / Q | I/Q r | Noise shape, 0.2–1 vs 5–7.5 MHz | What it shows |
|---|---|---|---|---|
| Work mode | 3.1 / 3.2 | −0.03 | +0.3 dB | CW at +1.55 MHz, 47.7 dB, image −30 dBc |
| 65:0 bit 5 cleared | 1.2 / 1.2 | −0.01 | +0.4 | Switches **off**: only the baseband floor is left |
| 62:3 bit 5 cleared | 3.9 / 3.7 | −0.04 | +0.1 | RF noise still mixed in, I and Q independent: the VCO still runs, off frequency. The CW is gone |
| 63:0 bit 4 cleared (synthesiser held) | 5.1 / 5.1 | +0.01 | +9.9 | VCO free-running and noisy. A carrier shows 6 MHz off with a normal image (−32 dBc), so the mixer is still quadrature |
| 65:0 bit 6 cleared | 2.8 / 2.9 | +0.06 | −2.8 | Weaker LO, still quadrature |
| Divided path, `freq` 2300–2400 | 2.7–3.1 (25–28 at 2340/2350) | ≤ ±0.06 | flat | Still mixing: the 8 MHz crystal comb appears at its predicted offsets up to 2400 MHz (PLL 2880, past the VCO top). No stall |

- No state produced correlated or one-sided I/Q, or LNA-shaped noise.
- No state showed envelope lines from the keyed 433 carrier: every one stayed at 1–12 dB, inside the noise range of the quiet captures. The same holds in work mode.

**Conclusions**
- **None of these bits stops the LO at a DC level:** the ones that cut the LO path park the mixer switches open, and the ones that break the PLL leave the VCO running free.
- **No other bit stops the VCO:** every 0x62 / 0x63 / 0x65 bit was already scanned (§3, §4).
- **A stuck LO would not help anyway.** With the switches held on, the mixer only passes what the LNA delivers at 0–20 MHz, and the LNA's 2.4 GHz-tuned load and coupling block that. 433 MHz or 2.4 GHz carriers would still be stopped by the TIA and low-pass. The only remaining mechanism would be second-order envelope detection, and the keyed 433 carrier showed none.

## 4e. Harmonic mixing: 433 / 868 MHz and 5 GHz through fractions of the PLL (2027-01-01)

[kbeckmann/esp32-multiband-sdr](https://github.com/kbeckmann/esp32-multiband-sdr) receives far outside 2.4 GHz on the ESP32-C6. Its mixer clocks are square waves derived from the PLL frequency P: V = 4/6·P and q = 1/6·P with the LO divider on, or q = 2/6·P with it off. Their odd harmonics make responses at n/6·P with n = 4a + b (divider on) or n = 4a + 2b (divider off), where a and b are odd harmonic numbers. A negative n gives an inverted spectrum. The C6 sets its divider with 0x62 reg 16 bit 3. The S3's 0x62 has only regs 0–12 (§3), so that register doesn't exist here. The S3 equivalent is 0x65 reg 0 bit 4, the 5/6 divider (§4).

**The crystal comb shows the same structure on the S3.** A 40 MHz comb seen through response n lands at an offset of −n·P/6 (mod 8 MHz, after the 16 MS/s fold), whatever the sign of n. I took wideband 2^18-sample captures at five tunings per path and measured the comb level at every n from −24 to 24:

| Path | Responses seen (dB over the median bin) | C6 model |
|---|---|---|
| Direct (divider off, P = LO) | n = +6 (main, ~31), n = −2 (~6) | n = 4a + 2b: +6, −2, −10, +14, … |
| Divided (0x65:0 bit 4, LO = 5/6·P) | n = +5 (main, ~33), n = −3 (~12) | n = 4a + b: +5, +1, −3, −7, +9, −11, … |

What each response would cover with the S3's VCO (2200–2842 MHz on COM6, §1):
- **−2/6, direct:** 733–947 MHz, which includes 868 MHz.
- **+1/6, divided:** 367–474 MHz, which includes 433 MHz.
- **−3/6, divided:** 1100–1421 MHz.
- **−11/6, divided:** 4033–5210 MHz, which includes 5 GHz Wi-Fi.
- **+14/6, direct:** 5133–6631 MHz; **+13/6, divided:** 4767–6158 MHz. Both include 5 GHz Wi-Fi.

**433 MHz through +1/6: hidden by the 2.4 GHz antenna, strong with a 433 MHz antenna.**
- **Source:** a LilyGO T3 v1.6.1 (SX1278, with its own antenna) sending a carrier at 433.92 MHz, 2 and 8 dBm, in bursts of at most 2 s at 10% duty. An RTL-SDR confirmed the carrier.
- **COM6, meander PCB antenna:** on the divided path at LO 2167–2173 MHz (P 2600.4–2607.6 MHz), so that 1/6·P sits about 0.1–0.7 MHz from the carrier, nothing appeared at the 1/6 offsets. The SX1278's own 5th harmonic, arriving through the main path, did show at the predicted offset (LO 2171: −1414 kHz, 6 dB at 2 dBm and 11 dB at 8 dBm).
- **Second board, 433 MHz monopole on the RF port:** an ESP32-S3 on an S3-CAM board, with its 0 Ω antenna-select resistor moved from the PCB antenna to the U.FL socket. A passive Wi-Fi scan confirmed the move: unplugging the U.FL cost 12–18 dB afterwards and changed nothing before.
  - **Result:** the same test receives the carrier at **53–55 dB over the median bin** (2 dBm). At LO 2167, 2169, 2171, 2173 and 2175 MHz the line sits at the predicted F − P/6, 3–7 kHz off (the two crystals' offset).
  - **Response check:** moving the SX by +200 kHz moves the line by +199 kHz, so it is a +1 response, not inverted. Its I/Q image is 20 dB down.
  - **Other lines:** there are lines at 5× and −3× the 1/6 beat (32–33 dB and 26–27 dB). On the divided path the SX's 5th harmonic through the main response lands at 5F − 5/6·P = 5(F − P/6), the same place as a 5th-order product of the strong 1/6 line, so the two can't be separated there. On the direct path, which has no 1/6 response, the real 5th harmonic is only about 3 dB at 2 dBm.
- **Earlier result explained:** the overtone reception in §1 (433 module at ×5 = 2169.56 MHz) was that module's harmonic, not 1/6 mixing. Both land at the same frequency when P = 6 × 433.9 MHz, because 5/6·P = 5 × 433.9.

**5 GHz through −11/6: not shown.**
- **Set-up:** with `losplit 2400` and `vcohold 2318 000 80 <LO kHz>` (cap code 000, r2 80), the PLL locks up to about 2839 MHz: the comb reads 20–25 dB at the predicted offsets. That puts −11/6·P on 5195–5205 MHz, around a 5 GHz access point on channel 40 (5200 MHz), with a phone streaming next to the board.
- **What appeared:** OFDM bursts carrying Wi-Fi's 3.2 µs cyclic prefix. The lag-51 correlation was 0.15–0.33, in two power classes about 9 and 20 dB over the floor.
- **Why they aren't 5 GHz:**
  - The CP correlation phase follows the LO at the main path's rate (n = +5), not −11. With LO steps of ±35.65 kHz, −11/6 predicts ∓90° and the main path predicts ±41°. The measured shifts were +29° and −46°, with the base tuning repeating at −50° and −51°.
  - The same bursts appear on the direct path at the same LO, where there is no −11/6 response.
  - This held again after the access point was forced to 20 MHz width.
- **Other sources found** at main-path tunings of 2318–2354 MHz:
  - An LTE-like TDD signal: 392–420 µs runs and a CP correlation at the 66.7 µs symbol lag.
  - Pairs of 357 µs bursts with a strong DC term, i.e. a rectified out-of-band signal.

**What leaks out: the 4/6 clock on the divided path.**
- **Method:** an RTL-SDR Blog V4 Lite looked for lines at n/6·P, at three S3 tunings plus a control. Its tuner locks only to about 1850 MHz, even with the R820T VCO limit raised in librtlsdr. So the S3 was moved down to divided LO 1849–1851 MHz (P 2218.8–2221.2), which puts its main LO (n = 5) in range as a reference.
- **Result** (31 Hz bins):
  - **n = 5 (the main LO):** 27–28 dB over the floor.
  - **n = 4, the V clock (4/6·P, 1479.2 / 1480.0 / 1480.8 MHz):** 24–28 dB, following the PLL at every tuning. That's only 2–4 dB under the main LO.
  - **n = 1, 2, 3:** not seen, so at least ~20 dB lower.
  - **Direct path (P 2216–2218):** nothing at n = 1, 2, 4 or 5. There is no reference line in range there, because the direct main LO is at 2216 MHz.
  - **Trap:** 1480.000 MHz is also 37 × 40 MHz, a crystal line present even with the S3 tuned elsewhere (about 11 dB).
- **Earlier attempt:** a first scan with 250 Hz bins at P ≈ 2603 / 2434 found nothing at n = 1–4.

**Classic ESP32 for comparison** (ESP32-PICO-D4 on the LilyGO, read only, with the RF test mode initialised):
- It has the same analog I2C blocks as the S3: 0x62 (host 1), 0x63 (host 0), 0x64 (host 0), 0x65 (host 4), 0x66 BBPLL (host 4), 0x67 (host 1), 0x68 (host 3), and 0x6a / 0x6b (host 2).
- 0x65 reads 63 88 00, as on the S3. 0x64 regs 4–10 read 48 12 10 4a 84 00 ff (S3: 44 12 10 48 94 00 ff).
- Reading them while its PHY receiver runs hangs the chip.
- With its receiver on channels 1, 6 and 11, the SX1278 saw nothing at P/6 (402–410 MHz) down to its floor (about −114 dBm in 10.4 kHz). The S3 didn't see that chip's 2.4 GHz LO either.

**868 MHz through −2/6 works too** (second board, direct path):
- **Result:** at LO 2600, 2602 and 2604 MHz, the SX1278's 2nd harmonic (867.84 MHz) appears at −(2F − 2/6·P), i.e. −1183.6, −515.6 and +148.4 kHz. It is 40 dB over the median bin at 2 dBm.
- **Response check:** a +100 kHz SX step moves it by −199 kHz, a −2 response (inverted), as the C6 model says.
- **Alongside:** the SX's 6th harmonic shows through the main path at 6(F − P/6), 29–30 dB.

**5 GHz works through +14/6 (direct) and +13/6 (divided)** (second board with a dual-band Wi-Fi antenna on the U.FL):
- **Why these responses:** this chip's VCO tops out at 2826 MHz (§1), so −11/6 can't reach channel 40 (it would need 2836 MHz). The same model gives n = ±14 on the direct path (n = 4a + 2b, e.g. 3V + q) and n = ±13 on the divided path (3V + q). At channel 40 (5200 MHz), they need P = 2228.571 MHz direct (`losplit 2210`, `vcohold 2229 -1 -1 2228571`) and P = 2400 MHz divided (LO 2000 MHz). Both tunings put the main response where there is no Wi-Fi.
- **Source:** the access point on channel 40 (20 MHz) with a phone next to the board uploading steadily at about 6 MB/s.
- **Burst gating fails under load:** the channel was busy more than half the time, so the median block power was the signal itself and almost nothing stood 6 dB above it. What works is ungated, whole-capture lag correlation at 51 samples (3.2 µs). The data symbols are 3.2 µs OFDM: the 12.8 µs (Wi-Fi 6) lag shows nothing.
- **Level:** median block power is 25.5–26 dB (direct) and 26–27 dB (divided), against 18 dB with the direct path aimed at an empty 5300 MHz and 14 dB with the divided path at LO 1960 MHz. The controls show no 3.2 µs correlation (0.004–0.008, against 0.10).
- **Proof of the response:** the CP correlation phase follows the LO at the rate of n, i.e. −360° × (n/6)·ΔP × 3.2 µs. Only captures free of an intermittent near-DC artifact (equal correlation at both lags, phase 0°) count.

| Path | Step | Measured | Predicted for the 5 GHz response | Predicted for 2.4 GHz alternatives |
|---|---|---|---|---|
| Direct, +14/6 | P ± 50 kHz | +133°, +132° / −134° | ±134° | ±58° (main) |
| Divided, +13/6 | LO ± 40 kHz | +120° / −117°, −118° | ±120° | ±46° (main), ±55° (n = 6 from channel 1) |

- **Earlier attempt:** during bursty traffic (video), the same +14/6 tuning showed 51 gated Wi-Fi runs at 9.5 dB in 0.2 s, with steps of +131° / −128°.

**Verdict:** the S3 has the C6's mixer structure. With an antenna for the band on its RF port, it receives 433 MHz through +1/6 (divided path), 868 MHz through −2/6 (direct path) and 5 GHz through +14/6 (direct) and +13/6 (divided). On COM6 the 2.4 GHz PCB antenna and match hid the sub-GHz responses. Sensitivity hasn't been measured: the sources were a nearby SX1278 at 2 dBm and a phone next to the board.

## 4f. ESP8266: the same PLL registers, no divided path (2027-01-01)

A NodeMCU-style ESP8266 (26 MHz crystal) was probed with our own receive-only PlatformIO firmware (station mode, promiscuous, no connect, scan or AP; TX and BBPLL blocks never written).

- **Same RF PLL layout as the S3:** block 0x62 (host 1) is the VCO / cap / cal block and 0x63 (host 0) the sigma-delta word, f = 19.5 MHz × (32 + W/65536) in r3–r5. 0x62 r0 bit7 = manual cap (r1 = cap code), r5 = calibrated cap readback, r7 = latched cal flags (bit7 done, c0 in range, d0/d8 below, e0/e8 above).
- **VCO range:** the vendor calibration, hooked so it runs at any frequency, locks from 2262 to 3012 MHz (cap 9f to 00). The r2 extra-cap field moves the ends to 2237–3023 MHz.
- **No divided path, no 433 response:** 0x65 r0 bit4 (the divider bit on the S3) does nothing here. With a 433.9 MHz module keyed next to the board (confirmed on an RTL-SDR every burst), neither the normal chain nor any single RX-off or gain bit let it reach the ADC.
- **Raw I/Q:** 0x60009830 holds the live ADC sample (bits [9:0] I, [19:10] Q, 10-bit signed; negate Q for the true spectrum). There is no dump engine: a CPU loop reads it at 6.9–7.1 MS/s free-running or 4.444 MS/s paced, at 160 MHz, with no anti-alias filter.
- **Gain freeze:** the SDK's `phy_disable_agc` only stops packet detection (it is `rom_chip_v5_disable_cca`, 0x60009b00 bit28); the AGC keeps running. Putting the pbus into debug mode (`rom_pbus_debugmode`, 0x60009b08 bit27) and forcing row 2 col 1 = 1fc, row 3 col 1 = 000, row 3 col 2 = 006 freezes the gain at max. Row 2 col 1 bits [8:3] are the main gain (1dc −3 dB, 1bc −12, 17c −20, 0fc −23 dB).

**Single-bit scan** at 2414 MHz with the gain frozen for each capture, rechecked against a CW tone from an S3 (2415 MHz, weakest step, 1 s bursts, 9 s rest):

| Register | Bit(s) | Effect |
|---|---|---|
| 0x61 h1 r0 | b4 / b5 | coarse Q / I DC-offset DAC bits (±137–139 LSB) |
| 0x61 h1 r1 b7, r2 b7, r8 b5, r10 b4 | | smaller DC shifts (16–48 LSB) |
| 0x61 h1 r4 | b7 (clear) | ADC output all zeros |
| 0x61 h1 r8 | b2 | Q path broken: I/Q balance −9.5 dB, tone −10 dB |
| 0x62 h1 r3 | b4 / b5 (clear) | LO off |
| 0x62 h1 r3 | b3 (set) | PLL loop opens, the VCO drifts and doesn't relock until the next cal |
| 0x63 h0 r2 | b0 | PLL out of lock (acts like a high frequency-word bit) |
| 0x64 h0 r4 / r5 / r7 | r4 b3, b7; r5 b1; r7 b2, b3, b6 | gain steps: −8.1, −20, −15.5, −4.4, −7.9, −3 dB |
| 0x65 h4 r0 | b5 / b6 / b7 (clear) | RX off |
| 0x65 h4 r3 | b4 (set) | RX off |
| 0x62 r4/r8/r10/r11, 0x65 r1/r2/r4 | all | nothing visible (a loop-speed effect would need a hop test) |

**Hazards — never write these on an ESP8266:** 0x68 h3 r0 = 3e (vendor 3f) and 0x6a h2 r4 = 1d (vendor 1f) each hang the chip at once, through EN reset (esptool can't connect); only a power cycle recovers it. The 0x6a write garbles the UART first, so both blocks are on the clock side. One more hang followed a ~14-minute pbus freeze; keep the freeze to a single capture.

## 5. Clock and ADC (BBPLL 0x66, dump engine)

- **Sample-rate taps:** only 80, 40 and 16 MS/s exist. DUMP_CONFIG (0x60033d90) selects bytes of a 25-byte raw bus: bytes 0–2 are 10-bit I/Q, and in receive mode the rest are constants and a flag byte. There is no filtered tap. With the TX side running, some of the "constant" bytes carry TX status. DUMP_CONFIG bit 24 is a change-triggered event-trace mode (§4c).
- **Dump registers:** poking every bit of 0x60033d00–0x60033dfc changed neither the rate nor the samples, in receive mode and again with the TX tone running, apart from DUMP_CONFIG.
- **Decimation** has no anti-alias filter, so offsets fold modulo the tap rate. Lower rates need a digital decimator (`chirp_corr` has a PIE decimator from 40 to 1 MS/s).
- **BBPLL 0x66 reg 4 (IDF-documented):**
  - **Bits:** RSTB_DIV_ADC (bit 0), MODE_HF (bit 1), DIV_ADC (bits 3:2), DIV_DAC (bit 4), DIV_CPU (bit 5).
  - **Value:** IDF writes 0x6B on every boot, and PHY init doesn't rewrite it.
  - **DIV_ADC test:** values 0–3, with and without the reset pulse, and even with a full BBPLL re-lock (`relock <div> 5`). The values stick but change nothing: rate, sample repeats, tone positions and noise are the same.
- **Re-lock safety:** park the other core with `esp_ipc_isr_stall_other_cpu`. `spi_flash_disable_interrupts_caches_and_other_cpu` hung and caused a watchdog reset.

## 6. Other analog blocks (map only)

| Block | Purpose | Tested here |
|---|---|---|
| 0x61 | ULP / brownout | — |
| 0x66 | BBPLL | §5 |
| 0x67 | Baseband: loopback enable (reg 0 bit 6), RX enable (reg 2 bit 5), RX filter codes regs 4/5 (eSpDR), TX low-pass regs 12–15 (0x0c/0x0d, 0x0e/0x0f), DC trim (reg 36) | §4b, §4c |
| 0x69 | SAR ADC | — |
| FE 0x60006000 (digital, 0x200 bytes, mirrored at +0x200) | Front end: tone generator (0x40/0x44/0x50), TX/RX clocks (0x110), pbus command (0x104), IQ correction bits (0x7c), IQ estimator (0x15c–0x164) | §4c |
| FE2 0x60005000 | Reads all zero (probably clock-gated) | — |
| pbus (behind FE 0x104) | 9-bit RF/baseband enable and gain words per row and column: row 0 bit 7, row 1 bits 4–6 = TX baseband, row 4 = loopback/TX path, row 5 = loopback gain | §4c |
| 0x6D | Digital regulators; APLL (host 3) | — |

## 7. Tools

Shell commands added to `firmware/apps/chirp_corr`:

| Command | Purpose |
|---|---|
| `tone`, `sweep` | Spectrum and peaks at a tuning; a frequency sweep. |
| `capscan <MHz> [r2 [r7 [blk reg val]]]` | Every cap code against the window flag, optionally with one other register changed. |
| `valsweep <blk> <reg> <from> <to> <MHz>` | Every value of a register at one tuning. |
| `ovr`, `i2cr`, `i2cw` | Override, read or write analog I2C registers 0–63 (0x62–0x65 and 0x67; 0x66 is refused). |
| `rwtest <blk> <from> <to>` | Write the inverse of each register, read it back, restore: shows which registers exist and are writable. |
| `shape <MHz> <tone_kHz> [blk reg val [reg2 val2]]` | DC, tone level, image and noise per band from 8 × 4096-point spectra, optionally with one or two registers changed. |
| `losplit`, `vcoext` | The divided-path split and the reg 2 bit 3 fallback. |
| `vcof <cal_MHz> <cap\|-1> <r2\|-1> <from_kHz> <to_kHz> <step_kHz> [blk reg val]x0..4` | VCO edge test: force the cap code, r2 and up to 4 other registers, step only the frequency word, and check the crystal comb for lock at every step (§1). |
| `vcohold <cal_MHz> <cap\|-1> <r2\|-1> <target_kHz> [blk reg val]...` | `vcof` at one frequency, left in place for other commands; `freq` undoes it. |
| `bpow <ms> [thr_dB]` | Gapless 16 MS/s power in 4 µs blocks: distribution, bursts, loud-minus-quiet band spectrum, lag correlation at 13/37/51/64 samples (Wi-Fi OFDM), and folds at 102.4 ms (beacons) and 97.3 ms (control). |
| `sdmjump <cal_MHz> <target_kHz> [mode]` | Calibrate at one frequency, then move only the frequency word. |
| `lostep <MHz> <tone_kHz> <step_kHz> <mode> [B [blk reg val]]` | A frequency-word step during a gapless capture, with the transient tracked. |
| `pn <MHz> <tone_kHz> [blk reg val]` | Phase noise around a tone, dBc/Hz per offset band. |
| `lf <tone_kHz> <half_kHz> <flags> [bbrrvv,...]` | Loop step probe: ±half SDM steps every 32 µs on core 0 during a 2^19 capture, coherent 64 µs fold, LO frequency (`LFP`) and amplitude (`LFA`) in 0.25 µs points, with the given 0x62–0x65/0x67 registers set for the capture and restored after. flags bit 1 = no stepping. About 200 ms a configuration. |
| `adcdiv`, `relock` | BBPLL DIV_ADC tests. |
| `hexd <from> <count>` | The packed capture from `stream <log2n> 1 3` as hex, 128 samples a line (about 60k samples/s over USB). |
| `rd <addr> [n]`, `wr <addr> <val> [mask]` | Read FE, FE2, NRX and BB words; read-modify-write FE and FE2 only. |
| `pbus <row> <col> [val]`, `pbmode 0\|1\|2` | `rom_pbus_force_test` + `rom_pbus_rd`; pbus work mode, debug (force) mode, or `rom_pbus_xpd_rx_on(0)`. |
| `selraw <cfg_hex> <n> [ctrl_hex]` | Up to 16384 raw dump-bus words for a DUMP_CONFIG value, as hex. |

`firmware/apps/chirp_tx` adds `cw` / `cwstat` (the continuous tone), `pchirp <half_span_kHz> <steps> <dwell_us> <sweeps> [mode 0|1|3|4] [offset_kHz]` / `pcstat` (dwell may be fractional; mode 4 = direct master writes), `pcloop off | pcloop <reg> <hex>...` (0x62 regs 4, 8, 10 and 11 only, set during a `pchirp` session and restored before it ends; the frequency words are unchanged), `i2cdiag` / `i2cfast` (the analog I2C master) (the PLL-stepped chirp: same band, length and rest limits as `cw`, half span at most 12 MHz; chirp L now from 64) and `ook` (the 433 module, bursts of at most 2 s at 10% duty).

nomodem's `apps/lab_shell.c` (changed by `firmware/nomodem.patch`) used to split at most 8 words and silently dropped the rest. The limit is now 20.

The host scripts are in `scripts/` (index in `scripts/README.md`); the raw logs and captures were not kept: `keyed.py`, `cw.py`, `regscan.py`, `loopscan.py`, `pnscan.py`, `lowfloor*.py`, `valsweep.py`, `dividers.py`, `vscw.py` / `vsan.py` (value sweeps with the CW tone), `shapescan.py`, `dcscan.py`, `vcoedge.py` / `veana.py` (VCO edge sweeps and their analysis) and `v433.py` (the edges confirmed with the 433 module); for the chirp tests `cap.py` (capture and dump), `ana2.py` (DAC chirps), `pana3.py` (PLL chirp, slot fold), `gana.py` / `inj.py` (glitches); for the loop scans `lfl.py` (rig and `lf` parser), `scan.py` (plan runner), `bitfx.py` / `banal.py` (per-bit regression, additive model), `curves2.py` / `fit2.py` (settling fit), `sarcal.py` (cap calibration), `pnx.py` (phase noise with registers set), `cmpl.py` (PLL chirp vs the linear ramp) `genfig.py` (`img/pll_loop.html`); for the loopback `lbk.py` / `lbsetup.py` (capture helpers, loopback set-up and teardown), `lbk1`–`lbk4.py` (building the loopback, knock-outs, reception), `lbk6.py` (filter sweeps), `genlpf.py` (`img/rx_lpf.html`), `an7.py` (bit-scan analysis), `lbk7.py` / `lbk8.py` (0x67 and FE bit scans), `vun.py` / `vfm.py` / `vfold.py` (VCO past the pull range), `cap6.py` / `mix.py` / `mix2.py` (direct-path and stuck-LO search), `lbk9`–`lbk12.py` (dump selector) and `trace2.py` / `rtrace.py` (call traces through `libphy.a` and the ROM).

`esp_sdr_i2c_write_in_session()` (new) writes without the driver mutex, for a helper acting for a task whose session holds it.

The register limit in `esp_sdr_i2c_read/write`, the RX override table and `i2cr` was raised from 31 to 63 so that 0x67 regs 32–56 can be reached.

Sources:
- [eSpDR](https://github.com/h0m3us3r/eSpDR): `docs/RADIO.md`, `docs/LO-EXTENSION.md`, `esp32s3/src/radio.c`, and [issue #3](https://github.com/h0m3us3r/eSpDR/issues/3).
- [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr): `docs/rx-controls.md`.
- ESP-IDF: `clk_tree_ll.h` and `regi2c_bbpll.h`.
