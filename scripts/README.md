# Host scripts

These are the Python scripts that drove the boards and analysed the captures. They were written as lab tools, not
as a library:
- Ports are hard-coded: `COM6` is the receive-only board running `chirp_corr`, `COM7` is the `chirp_tx` board.
- Outputs are JSON lines or `.npy` files in the working directory.
- Most have a usage line in their docstring.

They were recovered from the session logs after the working directory was cleared. A few may lag small edits made
inline during the runs.

Requirements: Python 3, `pyserial`, `numpy`. `txcheck.py` also needs `scipy`, and the figure scripts need their
JSON inputs, which were not kept.

## Common helpers
| Script | What |
|---|---|
| `lfl.py` | Serial helpers (`op`, `cmd`), the `Rig` class (COM6 + COM7, CW bursts with the enforced rest) and the `lf` parser |
| `cap6.py` | COM6 capture (`stream` + `hexd`) and tone analysis: PSD, fine frequency, level, concentration |
| `lbk.py`, `lbsetup.py` | DAC→ADC loopback capture helpers, and the loopback set-up and teardown (`Loop`) |
| `cap.py` | COM7 chirps plus a COM6 gapless capture, dumped to `.npy` |
| `cw.py`, `keyed.py`, `pcl.py` | Run COM6 commands during a COM7 CW burst, or while the 433 module is keyed. Send COM7 commands |
| `boot.py`, `listen.py`, `listen2.py`, `grab.py`, `watch.py` | Board reset, console capture and port watching |

## Tuning range and VCO edges (findings §1–2)
| Script | What |
|---|---|
| `vcoedge.py`, `veana.py` | VCO edge sweeps with `vcof` (forced cap code, SDM-only steps, crystal-comb lock test) and their re-analysis |
| `v433.py`, `h433.py` | Edges confirmed with the 433 module's crystal products. The 433 carrier received at its 5th and 6th harmonics |
| `lowfloor.py`, `lowfloor2.py`, `lowfloor3.py` | The direct and divided path near the old floor |
| `dividers.py`, `valsweep.py`, `confirm.py` | Bit and value searches in 0x64/0x65 for a sub-GHz divider, with the 433 carrier on and off |
| `wkey.py`, `wloop.py` | 5 GHz Wi-Fi through LO harmonics (2× and 3× LO), keyed by UDP broadcast or by speedtest load |

## RF PLL registers, loop and phase noise (findings §3)
| Script | What |
|---|---|
| `regscan.py` | `capscan` with each undocumented PLL bit flipped |
| `loopscan.py`, `pnscan.py`, `pnparse.py`, `pnx.py` | Frequency step and phase noise per bit flip, and phase noise with registers set |
| `vscw.py`, `vsan.py`, `shapescan.py`, `dcscan.py` | Value sweeps and single-bit scans against the CW tone: tone level, spectrum shape and DC |
| `scan.py`, `mkplanA.py`, `mkplanBC.py` | The `lf` step-probe plan runner and plan generators (single values, random combinations, inverted backgrounds) |
| `lfa.py`, `lfan.py`, `lfan2.py`, `reg.py`, `regtab.py`, `nib.py` | Step-response features and per-config or per-register comparisons |
| `bitfx.py`, `banal.py` | Per-bit regression, and an additive model over the random combinations |
| `curves.py`, `curves2.py`, `fit2.py` | Mean step responses and a damped-oscillation settling fit |
| `sarcal.py` | The cap-search (SAR) rerun under each configuration |
| `vun.py`, `vuna.py`, `vfm.py`, `vfold.py` | The VCO pushed past the pull range: peaks, cycle-slip FM rate and fold |
| `genfig.py` | Builds `img/pll_loop.html` |

## Chirps and glitches (findings §3)
| Script | What |
|---|---|
| `txcheck.py` | Offline check of the chirp_tx waveform and its bank seams |
| `ana.py`, `ana2.py`, `stft.py` | DAC chirps: matched filter, STFT track, and amplitude against frequency |
| `pana.py`, `pana2.py`, `pana3.py` | PLL-stepped chirps: follow, fold on the timetable, and slot-by-slot errors |
| `gana.py`, `inj.py` | The receiver's short glitches, and what injecting a captured glitch does to a sweep |
| `cmp.py`, `cmpl.py` | DAC chirp against PLL chirps against an ideal linear ramp |

## Loopback, baseband and front-end scans (findings §4b–4c)
| Script | What |
|---|---|
| `lbk1.py`–`lbk4.py` | Building the loopback, knock-out tests, and reception during it |
| `lbk5.py`, `lbk6.py`, `genlpf.py` | RX low-pass sweeps through the loopback, and `img/rx_lpf.html` |
| `lbk7.py`, `lbk8.py`, `an7.py` | 0x67 and FE single-bit scans with the loopback tone, and their analysis |
| `lbk9.py`–`lbk12.py` | Dump-selector survey: is there a digital TX tap? |
| `trace.py`, `trace2.py`, `rtrace.py` | Call traces through a `libphy.a` and ROM disassembly (needs `libphy.dis`, `rom.dis` and `phyfuns.json` generated locally) |

## Direct-path and stuck-LO tests (findings §4d)
| Script | What |
|---|---|
| `mix.py` | LO-path and pbus power-bit states: is there an unmixed RF path? |
| `mix2.py` | LO/PLL/divider-breaking states: can the mixer switches be left closed? |

## Harmonic mixing: 433 / 868 MHz and 5 GHz (findings §4e) and the second chip's VCO (§1)
The board port comes from `RXPORT` (default COM6 or COM14). `hl.py` is the serial session and `iqcap.py` the raw 16 MS/s capture (`stream` + `hexd`) they share.
| Script | What |
|---|---|
| `combcap.py` | Crystal-comb level at −n·P/6 (mod 8 MHz) for every n: which mixing responses exist |
| `cpcorr.py` | Wi-Fi OFDM check in saved captures: lag-51 (3.2 µs) correlation of loud runs |
| `vsweep.py` | Runs `vcof` sweeps on the direct path and logs them for `veana.py` (the second chip's VCO edges) |
| `fivg.py` | Burst-gated 5 GHz search: Wi-Fi-like runs and their CP phase at a list of tunings |
| `fivgn.py` | Ungated version for a busy channel: block-power percentiles and whole-capture lag-51 / lag-205 correlation with narrow lines notched, interleaved over the +14/6, +13/6 and control tunings |
