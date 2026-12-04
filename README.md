# PC-FX PDG Mednafen

PC-FX PDG Mednafen is a fork of [pce-devel/mednafenPceDev](https://github.com/pce-devel/mednafenPceDev) carrying five improvements to PC-FX emulation and a timing calibration against real hardware, produced while making the English translation patch for *AJW Queen of Queens*.

Two of them are correctness bugs in Mednafen's PC-FX core that had gone unfound for around twenty years. Every fix here was measured against real hardware captures or a first-principles test. Only the display option defaults (colour strength and the NTSC filter values) were set by side-by-side viewing. **Every claim below comes with a recipe to verify it yourself** from a stock tree.

> **Scope and testing.** This fork was made while producing one translation patch, and **it has only been tested on *AJW Queen of Queens*.** That is a real limitation and worth stating plainly.
>
> The fixes themselves are not game-specific, with one exception. The grey block fix and the colour matrix correction are bugs in Mednafen's RAINBOW and KING code — they affect any PC-FX title using FMV or YUV graphics. The seek latency and the drive timing are general CD behaviour, fitted on this game's discs. The NTSC filter is a display option. **Only the confetti repair is shaped around this game**, because it is triggered by encoding defects in these particular video streams.
>
> The changes in this build are the closest approximation of the PC-FX that the available test hardware allows. All measurements come from one console, a PC-FX Model B with a new replacement laser, captured over S-Video through a RetroTINK 2X at 60 frames a second. Each change is tied to a capture or a diagnostic-disc measurement and is documented with its cause and source. The testing is not exhaustive. The build improves on stock Mednafen in the areas measured, and other behaviour of the hardware remains untested. Areas with no surviving Hudson documentation, the HuC6271 above all, rest on retail-disc behaviour and captures. Results on other consoles, drives and capture chains may differ.
>
> If you run other PC-FX titles with this build, reports are welcome. For comparison, `pcfx.ntsc off`, `pcfx.chroma_gain 1.0` and `pcfx.gamma 1.0` turn off the display options and leave plain BT.601 colour (stock Mednafen's analog matrix is not selectable). The stock value of each drive and CPU timing setting is listed under [Settings](#settings).

**Patch:** [romhacking.net](https://www.romhacking.net/translations/7504/) · [archive.org](https://archive.org/details/pauldaniel-PCFX-english-translations)
**Footage:** [youtube.com/@paul_daniel_gaming](https://www.youtube.com/@paul_daniel_gaming)

---

## Contents

1. [Grey block fix](#1-grey-block-fix--rainbowcpp) — discarded quantizer opcodes
2. [Colour matrix](#2-colour-matrix--kingcpp) — wrong YUV→RGB coefficients
3. [NTSC signal simulation](#3-ntsc-signal-simulation--kingcpp--ntsc) — analog bandwidth filter
4. [Confetti bar repair](#4-confetti-bar-repair--rainbowcpp) — corrupt strip detection
5. [CD seek latency](#5-cd-seek-latency--scsicdcpp) — head travel delay
6. [Hardware timing calibration](#6-hardware-timing-calibration) — drive and CPU timing against a 60 fps capture
7. [Console-measured drive, KING and K-BUS timing](#7-console-measured-drive-king-and-k-bus-timing-2026-11-27) — diagnostic discs D1 and D2
8. [Console-measured CPU and video timing](#8-console-measured-cpu-and-video-timing-2026-11-29) — diagnostic disc D3
9. [Console-measured port, video and sound timing (2026-11-30)](#9-console-measured-port-video-and-sound-timing-2026-11-30), diagnostic disc D4
10. [Console-measured CPU, video, sound and drive timing (2026-11-30)](#10-console-measured-cpu-video-sound-and-drive-timing-from-diagnostic-disc-d5-2026-11-30), diagnostic disc D5
11. [Settings](#settings)
12. [Files changed and building](#files-changed)
13. [What was ruled out](#what-was-ruled-out)

---

## 1. Grey block fix — `rainbow.cpp`

### The symptom

Dark grey rectangles, uniform RGB(43,43,43), at columns 0–1 of strips 9–10 (screen x 0–31, y 144–175) during the Disc B scenario FMV, where real hardware shows black. More broadly: lifted black levels and colour speckle in every dark scene, on both discs.

### The cause

The RAINBOW encoder emits quantizer **rescale** opcodes *after* the last macroblock column of a strip, to set the quantizer up for the *next* strip. Mednafen's strip decoder is:

```c
for(int column = 0; column < 16; column++)
{ ... }
```

It exits the instant `column` reaches 16. Anything still in the bitstream after that is discarded. So the trailing rescale is never read, and the next strip decodes with a stale quantizer.

### The proof

Probing the bits left unread after the loop, frame 99 of the Disc B scenario FMV:

```
strip  6  q0=3 : DC(0) padding only
strip  7  q0=3 : DC(0) padding only
strip  8  q0=2 : RESCALE(q0->3) then padding      <- discarded
strip  9  q0=2 : RESCALE(q0->3) then padding      <- discarded
strip 10  q0=3 : RESCALE(q0->2) RESCALE(q0->3)
strip 11  q0=3 : RESCALE(q0->2) RESCALE(q0->3)
```

Every strip is arranging to hand q0=3 to the next one. Strips already at 3 carry no rescale; strips sitting at 2 carry one that restores 3. Mednafen throws it away, so strips 9 and 10 begin at q0=2 and their leading columns decode one quantizer step too weak. The affected blocks are DC-only, so the quantizer does essentially all the work: dc=−85 at q0=3 clamps to black; the same dc at q0=2 lands at luma 43.

### Independent confirmation from hardware

Output luma is `q × dc / 2 + 128`, so the quantizer a real PC-FX must be using can be solved directly from a hardware capture:

```
q_required = 2 × (hw_luma − 128) / dc
```

| strips | q required by hardware | q Mednafen used | |
|---|---|---|---|
| 4–5 | 1.00 | 1 | agree |
| 6–8 | 3.01 | 3 | agree |
| **9–10** | **3.00** | **2** | **disagree** |
| 11 | 2.98 | 3 | agree |

Hardware independently demands exactly the value the discarded opcodes would have set, and agrees with Mednafen everywhere the opcodes weren't discarded.

### The fix

After the 16-column loop, before chroma interpolation, drain trailing rescales: while bytes remain, peek 9 bits through `dc_y_qlut`; stop at the first code below 0x10 (the zero padding); otherwise consume it and apply the same rescale body `get_dc_coeff` uses.

### Validation

| | before | after |
|---|---|---|
| FMV grey blocks | 95 | **1** |
| BIOS boot logo, cold boot | — | **pixel-identical** |
| Key Tips portrait screen | — | **pixel-identical** |
| hardware error, 45 matched frame pairs | 6.60 | **4.56** |
| artifact region vs hardware | 38.42 | **4.52** |
| rest of frame vs hardware | 5.88 | **4.51** |

The new code executes **zero times** on cold boot, wrestler select, results screen, menus and the Key Tips clip — it is inert on every non-FMV path, which is why those come back pixel-identical.

### Verify it yourself

`docs/RAINBOW_probe_howto.txt` is a self-contained diagnostic you can drop into a **stock** `rainbow.cpp` in about ten minutes. It prints the table above from your own build. No trust required.

---

## 2. Colour matrix — `king.cpp`

### The symptom

Muted red, washed-out saturated blue, muted yellow versus real hardware. Confirmed not a display issue: correct on both CRT and capture.

### The cause

`RebuildUVLUT` uses these coefficients:

```
R = 1.1398 V
G = −0.3946 U − 0.5805 V
B = 2.0320 U
```

Those are exactly the **analog YUV** matrix — the composite-video one, where U and V are pre-scaled by 0.492 and 0.877. But RAINBOW is a motion-JPEG decoder, and JPEG is defined on **full-range BT.601 YCbCr**:

```
R = 1.402 Cr
G = −0.344 Cb − 0.714 Cr
B = 1.772 Cb
```

Red-from-V is 19% low. Blue-from-U is 15% high. This is not a matter of taste; the constants are recognisable on sight to anyone who has implemented either matrix. The conversion also truncated toward zero via an `(int)` cast — the source carried a `FIXME: Use lrint()?` on that exact line.

### The proof — a round trip, no capture needed

Encode a known colour as BT.601 (what a motion-JPEG encoder does), decode it with each matrix, compare to the original:

| colour | target | stock decode | BT.601 decode |
|---|---|---|---|
| saturated red | (255, 0, 0) | (221.5, **19.2**, 0) | (254.9, 0, 0) |
| Aja Kong's singlet red | (190, 40, 45) | (170.4, **51.1**, 39.1) | (190.0, 40.0, 45.0) |
| strong yellow | (235, 215, 40) | (228.6, 222.8, **16.5**) | (235.0, 215.0, 40.1) |
| menu blue | (40, 60, 200) | (45.6, 53.5, **219.0**) | (40.0, 60.0, 199.9) |

**Mean error over ten test colours: stock 9.34, BT.601 0.04.**

BT.601 round-trips exactly. The stock matrix fails in precisely the way the symptoms describe: red loses saturation *and gains green* (muted, pinker); yellow loses red and shifts green; blue overshoots toward white.

### The fix

BT.601 coefficients × an adjustable chroma gain, `lrint` instead of truncation, plus a midtone gamma stage (below 1.0 pulls midtones down while leaving black and white alone — this is what turns bright red into crimson; chroma gain purifies hue but *raises* red, so it cannot do that on its own).

### Validation against a photograph of the real costume

| | R | G | B | G/R | B/R |
|---|---|---|---|---|---|
| WWF photograph of Aja Kong's singlet | 175 | 81 | 64 | 0.460 | 0.368 |
| this build, settled settings | 195 | 86 | 53 | 0.442 | 0.272 |
| stock Mednafen | ~170 | ~105 | ~72 | ~0.62 | ~0.42 |

Green-to-red within two points of the fabric. Skin blue-to-red 0.43 (natural) against 0.34 (orange cast) when gamma was pushed too far — the setting was backed off until skin read correctly, then verified against the photo.

### Verify it yourself

Open `king.cpp`, find `RebuildUVLUT`, read the four coefficients, and compare them to any reference for analog YUV versus BT.601 YCbCr. That's a thirty-second check. The round-trip test is a dozen lines in any language.

---

## 3. NTSC signal simulation — `king.cpp` + `ntsc/`

### The symptom

240p content on a modern display shows hard diagonal edges as a staircase. Worst case: long black hair against a light background. A CRT handles it beautifully; an LCD does not.

### Why scalers cannot fix it

The stepping is in the source pixels — it is the same data a real PC-FX sends to a CRT; the CRT makes it look better on the way out. Interpolation can only average between existing pixels. It cannot reconstruct the intermediate values an analog signal actually carried.

hq2x, SABR and the 2xsai family are worse than useless here. They analyse edges and synthesise new pixels, which suits hand-drawn sprite art. PC-FX FMV is downsampled video and was never meant to be seen as discrete pixels.

### What does fix it

blargg's `snes_ntsc` (LGPL) recreates the analog bandwidth limiting and chroma bleed of a real composite or S-Video path. A hard black-to-white edge comes out as a genuine gradient with real intermediate values — the steps are **filled in**, not blurred.

Measured on a hair edge, steepest single-pixel luma jump:

| | jump | mean slope |
|---|---|---|
| unfiltered | 140.0 | 7.52 |
| S-Video, defaults | 67.0 | 7.82 |
| S-Video, sharpness/resolution −1 | 31.0 | 4.65 |

Mean slope at defaults is essentially unchanged from unfiltered, so overall detail survives while the steepest edges are more than halved.

### How it is wired in

Input is the core's RGB888 line, reduced to RGB16 (rounded, not truncated — a bare mask biases the whole picture darker by about 1%). Output is 32-bit straight back into the surface. Geometry: 3 pixels in, 7 out, so 256 becomes 602; the PC-FX framebuffer is already 1024 wide so nothing reallocates. Only the 256-wide mode is filtered.

Five modes — `off`, `svideo`, `composite`, `rgb`, `monochrome` — and six tuning values. The tuning values are **offsets from the chosen preset**, so 0.0 means "use the preset as its author intended." (An earlier revision assigned them instead, which clobbered S-Video's own sharpness and switched its fringing back on. Fixed.)

An edge gate decides where the filter applies. It measures luma contrast across five source pixels. Below `pcfx.ntsc.edge_lo` (default 14) a pixel gets no edge reconstruction, so the console's own gradient steps are not sharpened into visible bands. At or above `pcfx.ntsc.edge_hi` (default 44) the filter applies in full, and between the two it fades in. Setting both to 0 filters every pixel.

Each line is padded with its own first and last pixels rather than the library's black, so the picture edges do not darken.

### Verify it yourself

Set `pcfx.ntsc rgb` and look at any long-haired wrestler on the select screen. Then set it `off`. The difference is not subtle.

---

## 4. Confetti bar repair — `rainbow.cpp`

### The symptom

Partial-width coloured noise across one 16-pixel strip for one to three frames during FMV, on reproducible triggers: Manami Toyota's dropkick and bridge-to-pin, Akira Hokuto's body slam, northern lights bomb and tope con hilo.

### The cause

A mid-strip decode desync. **Real hardware shows a milder artifact at the same points** — verified by capture — so the encoding in the game is genuinely defective. The implementations differ in how gracefully they degrade, not in whether they hit bad data.

### The fix

Condemn a strip on either of two independent triggers: the decoded picture measures as noise on luma **and** chroma (chroma matters: the dropkick corruption is coloured and scores near zero on luma alone), or the block runs more than 8 bytes short of its declared size. Repair by repeating that strip from the previous frame. Real PC-FX hardware already pauses video during disc access, so a briefly repeated frame reads as normal.

### Validation

22 repairs across 250,000 strips. Not visible in gameplay; findable only in the log. A magenta test build confirmed every repair reaches the screen and every observed glitch had a matching log entry.

---

## 5. CD seek latency — `scsicd.cpp`

Mednafen jumps between FMV clips instantly. Real hardware moves a laser head, so there is a visible gap. Added a head-travel-proportional delay in `DoREADBase`, reusing the PC Engine CD seek model `get_pce_cd_seek_ms` from `seektime_pce.h`, by Dave Shadoff, scaled by `pcfx.cd_seek_scale`. Game music continues through the gap exactly as on hardware, confirming the delay is scoped to video-clip data reads. It was first set by eye at 0.5. Since November 2026 it is split into a forward scale (0.35) and a backward scale (0.69), fitted to load gaps in a hardware capture (section 6).

---

## 6. Hardware timing calibration

Frame-counted against a 60 fps capture of a near-new PC-FX running the original discs. Full method and numbers: `docs/PCFX_QoQ_HARDWARE_CALIBRATION_REPORT.txt`.

**The problem.** Stock FMV ran short: the Disc A intro took 122.14 s against 124.22 s on hardware. Boot loads ran 3.6 s short and the Disc A match load 5.4 s short.

**The cause was the drive, not the CPU.** On hardware the drive stops when its buffer is full, restarts only once the game has drained it to a low level, and delivers late after a restart, so the game briefly holds the picture. Mednafen's drive restarts the moment one sector fits, so FMV never waits. Loads were short because Mednafen's drive is ready at once after a reset and never spins down.

**What changed:**

- Drive read-ahead model: 240 KB buffer, 28 KB restart level, 280 ms restart delay.
- Seek split into forward (0.35) and backward (0.69) scales on the PC Engine curve.
- 1.92 s drive reset delay, and a spin-up delay after 10.5 s of idle.
- V810 flag-use stall, ported from Sauce's [PCFXemu](https://github.com/gameblabla/pcfxemu) (cc3ab0b), based on David Shadoff's hardware measurement.
- Timer zero flag fix, ported from PCFXemu (5b28a36).
- KRAM and VDC data-port write costs, added as settings and off by default. The KRAM cost has no measurable effect on this game. A VDC cost of 36 clocks fixes two black holds that run about 0.1 s short, but it nearly doubles the VS-screen name dissolve (hardware 19 fields, stock 18, with the cost 34).

**Result.** Disc A intro 124.06 s against 124.22 s on hardware. Every load is within 0.15 s of hardware. Pictures are identical to the stock drive model, and the Linux and Windows builds give identical frames.

**Tested and left out:** PCFXemu's measured seek curve (`seektime_pcfx.c`), its 1.5 s spin-down threshold, its ef7b891 memory timing model and a fixed per-command latency. The report gives the reason for each.

---

## 7. Console-measured drive, KING and K-BUS timing (2026-11-27)

The figures in this section were read from 60 fps captures (720x480) of a real PC-FX running two purpose-built diagnostic discs. The discs time their own drive and video-memory operations and print the results on screen. Two values also rest on the Queen of Queens console capture of section 6: the seek table's rows for seeks of 2,000 to 21,000 sectors, and the KING port cost. No value here was chosen by eye.

**Seek model.** The seek delay of section 5 scales the PC Engine CD curve. That curve was never measured on a PC-FX and no pair of scales fits the console: the PC-FX drive's seek time rises much less with distance, and a read at the spot the head already sits on costs no seek. `pcfx.cd_seek_model 1`, now the default, keeps the PC Engine curve only as the measure of distance and takes the time from a table of console figures. The diagnostic disc gives the rows for short seeks and for seeks of 46,000 sectors and more. The rows in between (forward about 2,500 and 21,000 sectors, backward about 2,200 and 15,000) are fitted to the nine Queen of Queens load gaps of section 6, re-measured on 2026-11-28 with the drive log: every load within 0.10 s of the console (table below). `pcfx.cd_seek_model 0` is the scaled curve of sections 5 and 6 at its 2026-11-03 values.

**KING port cost.** A loop that takes 131,072 bytes from the drive by CPU handshake runs in 260 and 262 fields on the console and in 204 to 213 with stock timing. The drive's own handshake cannot explain the gap, because DMA reads on the same console run at the drive's full rate. `pcfx.king_io_clocks` charges extra CPU clocks for each access to a KING port other than a KRAM data access. 14 gives 259 to 262 fields, matching that loop, but slows the Queen of Queens disc A boot load to 12.69 s (console 11.48 s): its loader reads a status port and a data port for every byte and falls behind the drive above 8. The default is 8, the largest value that keeps that load at console time. At 8 the diagnostic loop runs faster than on the console. Section 9 sets it to 0 after diagnostic disc D4 timed the KING ports directly.

| Drive test (fields) | Console | Before | Now |
|---|---|---|---|
| Repeat open | 7 to 8 | 11 to 14 | 8 to 9 |
| First open, mid disc | 41 | 32 to 34 | 40 to 41 |
| First open, 46,000 sectors further out | 38 | 26 to 28 | 38 |
| Seek outward, 124,000 sectors | 45, 45, 44 | 34 to 36 | 44 to 45 |
| Seek inward, 124,000 sectors | 49, 57 | 64 | 51 to 52 |
| DMA read, 16 / 40 / 64 / 120 sectors | 16 / 24 / 36 / 56 | 15 to 23 / 24 to 33 / 34 to 42 / 56 to 65 | 15 / 25 / 34 to 35 / 57 |
| CPU read, 64 sectors | 260, 262 | 204 to 213 | 259 to 261 at `king_io_clocks` 14; faster at the default of 8 |

**KRAM access cost.** The time the CPU needs for one KRAM access depends on how many K-BUS cycles of that KRAM bank the microprogram has in use. `pcfx.kram_cost_model 1`, now the default, charges each access by that count. Planes hidden by priority use no cycles: with every plane hidden the console's write time is the free-bank figure.

| KRAM access in a dense loop (ns) | Console | Now |
|---|---|---|
| Write, no cycle in use | 379 | 373 |
| Write, 2 cycles in use | 463 | 467 |
| Write, 4 cycles in use | 583, 588 | 607 |
| Write, 6 cycles in use | 797 | 794 |
| Write, 8 cycles in use | 1259, 1288 | 1262 |
| Read, no cycle in use | 1139 | 1121 |
| Read, 8 cycles in use | 3644 | 3646 |

Gameblabla measured the KRAM write on a console before us ([PCFXemu](https://github.com/gameblabla/pcfxemu), DIAG7 and DIAG12). His 378 ns agrees with our 379 ns for a free bank, and his 567 ns sits beside our 583 to 588 ns with 4 cycles in use. His 1606 ns for every slot busy differs from our 1259 to 1288 ns. `pcfx.kram_cost_model 0` keeps the earlier fixed charges, `pcfx.kram_write_clocks` and `pcfx.kbus_wait_clocks`, which were set from his figures.

**K-BUS arbitration.** Hudson's HuC6272 manual (C6272_2, 3.2.2) gives the order in which KRAM requests are served: background fetches, HuC6271, SCSI, CPU. On the console a SCSI DMA alone into a bank with all 8 cycles in use arrives intact and on time. When a RAINBOW transfer reads that same bank while the DMA writes it, the DMA's data does not arrive: a film read this way fell from 20 frames a second to 1 or 2. With 4 or 6 cycles in use the film ran at 20. `pcfx.kbus_arbitration 1`, now the default, reproduces this: the DMA runs and its words do not reach KRAM. Queen of Queens, which plays its video with 8 rotation fetches in one bank and reads and writes opposite banks, is identical frame for frame with the setting on and off.

**Plane combinations.** The same manual (C6272_3, Reference a, II) lists 25 combinations of KING background planes by colour mode that can be displayed. A 16M or 64K colour plane is displayed alone. On the console a combination outside the table showed no KING plane. `pcfx.king_plane_table 1`, now the default, reproduces that.

**Retail check (2026-11-28).** Queen of Queens loads on the default settings against the console capture of section 6. Spin-up is normalised to the console's idle time where the run's idle time differed. Seconds.

| Load | Console | Now | Error |
|---|---|---|---|
| Disc A boot | 11.484 | 11.584 | +0.100 |
| Disc B boot | 11.634 | 11.533 | -0.101 |
| Disc A title to menu | 1.616 | 1.626 | +0.010 |
| Disc B title to menu, 1st | 0.833 | 0.786 | -0.047 |
| Disc B title to menu, 2nd | 0.883 | 0.786 | -0.097 |
| Disc B Scenario start to intro | 2.533 | 2.448 | -0.085 |
| Disc B intro end to select | 1.367 | 1.320 | -0.047 |
| Disc A match load | 14.083 | 14.167 | +0.084 |
| Disc B match load | 10.717 | 10.815 | +0.098 |
| Disc A entrance clip change | 11.116 | 11.166 | +0.050 |
| Disc B entrance clip change | 11.183 | 11.149 | -0.034 |

The console's Disc B boot takes 0.150 s longer than its Disc A boot although its seeks are shorter, so no seek table brings both boots closer than about 0.10 s. The Disc B Scenario intro plays in 23.936 s and 20.844 s (console 23.950 s and 20.883 s).

**Not covered by a console figure.** The measurements come from one console.

- Single seeks between about 700 and 46,000 sectors forward and 700 and 124,000 backward. Between the diagnostic rows the table uses rows fitted to Queen of Queens load gaps, which hold one to ten seeks each, and interpolates.
- KRAM access with an odd number of cycles in use, and reads with 2, 4 or 6. These are interpolated.
- The split of the KING port cost between port kinds.
- Whether the DMA's words are lost or late in the arbitration case. The console shows the outcome only.
- The first open after power-on, which runs 8 fields fast, and the first read after several idle minutes, which the spin-down model of section 6 delays by about 190 fields where the console showed no delay.
- Scenes that redraw large objects into KRAM every frame load the console more than the emulator.

---

## 8. Console-measured CPU and video timing (2026-11-29)

A third diagnostic disc, D3, ran on the same PC-FX, captured at 60 fps (720x480). It times CPU loads, stores, multiplies, divides and port accesses in loops of known length, and reads the HuC6261 and HuC6270 status under known display settings. Each of the seven settings below defaults to the console's figure. Its stock value restores stock Mednafen behaviour.

- **Work RAM data access** (`pcfx.ram_wait_clocks` 2, `pcfx.ram_row_clocks` 2). LD.W from work RAM takes 5.1 clocks on the console against 3.0 stock, ST.W 3.0 against 1.0. Two LD.Ws 512 KB apart take 13.2 clocks a turn on the console and 13.0 with these values. Instruction fetches are not charged.
- **BIOS ROM data access** (`pcfx.rom_wait_clocks` 1). LD.H from the ROM takes 6.1 clocks against 5.0.
- **HuC6261 reads** (`pcfx.vce_read_clocks` 1). IN.H from the status port takes 8.2 clocks against 7.0. Section 9 returns it to 0.
- **HuC6270 VRAM write pace** (`pcfx.vdc_write_pace` 15). Back-to-back OUT.H to VRAM takes 16.2 clocks a write on the console (18.6 in burst mode) against 9.0 stock. 15 gives 17.0. A write that comes later than that costs nothing extra. `pcfx.vdc_data_write_clocks` is separate and stays 0.
- **MUL and DIV** (`pcfx.muldiv_extra_clocks` 1). MUL takes 14 clocks against 13, DIV 39 against 38. MULU and DIVU were not measured and are unchanged. The Virtual Boy core is unaffected.
- **HuC6261 field flag** (`pcfx.field_flag_blanking` 1). In interlace the fields alternate on screen, but bit 14 of the status register, read just after each vertical blanking interrupt, was 0 in all 60 fields. The setting clears it outside lines 22 to 261. In the display period it reads as before, which D3 did not measure. Section 9 returns it to 0 after D4 read the flag on every raster.
- **HuC6270 sprite limits** (`pcfx.vdc_sm_sprite_limit` 1). 8 sprite patterns a line in sprite mode SM 2 and 4 in SM 3 at the standard 256-dot setting (HSR 0202H, HDR 041FH). Other horizontal settings keep 16. The PC Engine core is unaffected.

| D3 test 03, figure printed by the disc | Console | Before | Now |
|---|---|---|---|
| MUL loop | 200 | 190 | 200 |
| DIV loop | 450 | 440 | 450 |
| LD.W work RAM | 111 | 90 | 110 |
| ST.W work RAM | 90 | 70 | 90 |
| IN.H HuC6261 | 142 | 130 | 140 |
| OUT.H VRAM | 162 | 90 | 170 |
| OUT.H VRAM, burst | 186 | 90 | 170 |
| Two LD.W rows | 192 | 170 | 190 |
| LD.H BIOS ROM | 121 | 110 | 120 |

**Retail check (2026-11-29).** Queen of Queens on the default settings against the console capture of section 6, measured as in section 7. Seconds.

| Load | Console | Before (11-28) | Now | Error |
|---|---|---|---|---|
| Disc A boot | 11.484 | 11.584 | 11.567 | +0.083 |
| Disc B boot | 11.634 | 11.534 | 11.517 | -0.117 |
| Disc A title to menu | 1.616 | 1.626 | 1.656 | +0.040 |
| Disc B title to menu, 1st | 0.833 | 0.786 | 0.802 | -0.031 |
| Disc B title to menu, 2nd | 0.883 | 0.785 | 0.803 | -0.080 |
| Disc B Scenario start to intro | 2.533 | 2.448 | 2.434 | -0.099 |
| Disc B intro end to select | 1.367 | 1.321 | 1.321 | -0.046 |
| Disc A match load | 14.083 | 14.167 | 14.191 | +0.108 |
| Disc B match load | 10.717 | 10.815 | 10.848 | +0.131 |

The Disc A intro runs 124.126 s from NEC logo to title (console 124.216 s, before 124.093 s), and its largest scene-cut drift is 0.295 s (before 0.329 s). The Disc B Scenario intro plays in 23.987 s and 20.810 s (console 23.950 s and 20.883 s). Against the 2026-11-28 build with the same key presses, the Disc B scenario run (intro, VS screen, match load and about three minutes of the match) is 99.3% frame-identical. In the Disc A and Disc B menu-and-match runs the remaining differences are fade steps and the same move videos at shifted times, because the key presses land at different moments of the game. No picture is missing or wrong. With all seven settings at their stock values the build gives the same frames and drive commands as the 2026-11-28 build.

**Not covered by a console figure.**

- LD.B, LD.H, ST.B and ST.H to work RAM, MULU and DIVU.
- VRAM writes spaced at other intervals, VRAM reads, HuC6261 writes and KING register writes other than KRAM data.
- Sprite limits at horizontal settings other than the standard one, and the field flag during the display period.
- The disc's flight tests still run the CPU faster than the console. These settings close about a quarter of that gap. The rest lies in costs D3 does not isolate.

## 9. Console-measured port, video and sound timing (2026-11-30)

A fourth diagnostic disc, D4, ran twice on the same PC-FX, captured over S-Video through a RetroTINK 2X at 60 fps (720x480) with sound. It times each instruction and port access in runs of 16, reads the video chips raster by raster and measures the PSG from the capture's sound. The two runs agree to within 1 clock on every CPU, port and video timing figure. Its CD drive tests failed through a fault in the disc's own SCSI code, so D4 settles nothing about the drive. The full findings, with the cause of the drive failure (corrected after D5, section 10), are in `docs/D4_CONSOLE.txt`.

D4 times each port access back to back. A read holds the CPU until the data arrives, so its back-to-back time is its cost. A write can overlap the instructions after it, so this commit leaves write costs until D5 measures them in context. The changes in this commit:

- **KING port cost** (`pcfx.king_io_clocks` 0, was 8). IN.H from every video chip port takes 7.24 clocks on the console and OUT.H 5.71, KING included. At 8 the KING ports cost 15.00 and 11.94. At 0 they cost 7.00 and 3.94, like the HuC6261 and HuC6270 ports. The earlier 8 stood in for the slow CPU handshake read of diagnostic disc D1 (section 7). D4 shows the port charge is not the cause of that.
- **HuC6261 read cost** (`pcfx.vce_read_clocks` 0, was 1). IN.H from the status port takes 7.24 clocks, against 8.00 at 1 and 7.00 at 0. D3's 8.2 came from one read a loop turn.
- **HuC6270 VRAM read pace** (`pcfx.vdc_read_pace` 20, new). Back-to-back IN.H from VRR takes 23.7 to 24.0 clocks on the console in display, blanking and burst mode, against 7.0 stock. A read of VRR, or a write of MARR, starts the fetch of the next word. A read that comes later than the pace costs nothing extra, as with `pcfx.vdc_write_pace`.
- **KRAM reads by K-BUS cycles in use** (`pcfx.kram_cost_model` 1). The read cost now rises in the console's two steps: 15.94 to 16.41 clocks with 0 to 3 cycles of the bank in use, 25.31 to 25.55 with 4 to 7, 82.50 with 8. The earlier table rose at every cycle, interpolated between two D2 figures. The write table stays as D2 set it (see below).
- **HuC6261 field flag** (`pcfx.field_flag_blanking` 0, was 1) and **odd interlaced field** (`pcfx.interlace_odd_262` 1, new). In interlace the flag holds its field's value on every raster, blanking included, as stock has it. The odd field is 262 rasters (0 to 261) and the even field 263 (0 to 262). Stock runs 263 in both. Because the odd field's display runs to its last raster, its vertical blanking interrupt falls in the even field that follows, which is why D3, reading the flag just after that interrupt, read 0 in every field.
- **SATB DMA length** (`pcfx.satb_dma_clocks` 1093, new). The SATB DMA end flag comes 4305 to 4320 CPU clocks after the start of vertical blanking on the console and 4020 to 4050 stock, about 69 HuC6270 clocks later at the 5 MHz dot clock. 1024 is stock. The result line drops the last digit of the clock figure (28 characters a line), and each figure is a multiple of 15 clocks, which restores it.
- **PSG channel 2 waveform write block** (`pcfx.psg_lfo_write_block` 1, new). Hudson C6230 2.2.2 states that channel 2's waveform cannot be written while R09 is 80H or more. D4 wrote it that way by mistake, and the console's channel 1 pitches (466, 583 and 27.3 Hz at depths 1, 2 and 3 for F 100H) are exactly those of a modulation datum of 0, so the writes did not happen. Stock took them.
- **PSG volume steps** (`pcfx.psg_volume_steps` 1, new). Main volume and balance step about 3 dB on the console's left channel (2.9 to 3.5 dB), as Hudson C6230 gives for R01 and R05. Stock takes 4.5 dB from 9 to 8 and 1.5 dB from 8 to 7, a table measured on the PC Engine's HuC6280. The setting makes both of those steps 3 dB. On the right channel the console's main volume steps below 8 were smaller (2.7 to 1.4 dB), which the capture chain may account for.

| D4 test, clocks unless stated | Console | Before (11-29) | Now |
|---|---|---|---|
| 07 KING status, IN.H | 7.24 | 15.00 | 7.00 |
| 07 KING REG.30, OUT.H | 5.71 | 11.94 | 3.94 |
| 07 HuC6261 status, IN.H | 7.24 | 8.00 | 7.00 |
| 07 HuC6270 VRR, IN.H | 23.99 to 24.00 | 7.00 | 23.62 |
| 11 HuC6270 VRR, display, blanking, burst | 23.7 to 23.9 | 7.0 to 7.3 | 23.2 to 23.4 |
| 17 KRAM IN.H, 0 to 3 cycles in use | 15.94 to 16.41 | 17.81 to 25.78 | 15.94 to 16.17 |
| 17 KRAM IN.H, 4 to 7 cycles in use | 25.31 to 25.55 | 31.88 to 57.89 | 25.08 |
| 17 KRAM IN.H, 8 cycles in use | 82.50 | 71.72 to 71.95 | 82.27 |
| 14 Interlace, odd field's last raster | 261 | 262 | 261 |
| 14 Interlace, odd field's flag at raster 0 | 1 | 0 | 1 |
| 12 SATB DMA end from vertical blanking | 4305 to 4320 | 4020 to 4050 | 4320 |
| 26 LFO at depths 1, 2, 3 (Hz) | 465, 578 to 583, 27.3 | 437 to 438, 396 to 451, 254 to 1311 | 466.0, 582.6, 27.3 |
| 26 Main volume 9 to 8, 8 to 7 (dB, left) | 3.0, 3.2 | 4.6, 1.5 | 3.0, 3.0 |

The register writes stay at 3.94 against the console's 5.71 until D5 (below).

**Retail check (2026-11-30).** Queen of Queens on the default settings against the console capture of section 6, measured as in section 7, with the key presses of the 2026-11-29 runs. Seconds.

| Load | Console | Before (11-29) | Now | Error |
|---|---|---|---|---|
| Disc A boot | 11.484 | 11.567 | 11.567 | +0.083 |
| Disc B boot | 11.634 | 11.517 | 11.500 | -0.134 |
| Disc A title to menu | 1.616 | 1.656 | 1.656 | +0.040 |
| Disc B title to menu, 1st | 0.833 | 0.802 | 0.802 | -0.031 |
| Disc B title to menu, 2nd | 0.883 | 0.803 | 0.802 | -0.081 |
| Disc B Scenario start to intro | 2.533 | 2.434 | 2.440 | -0.093 |
| Disc B intro end to select | 1.367 | 1.321 | 1.320 | -0.047 |
| Disc A match load | 14.083 | 14.191 | 14.191 | +0.108 |
| Disc B match load | 10.717 | 10.848 | 10.848 | +0.131 |

Every load is within 0.134 s of the console (before 0.131 s). The Disc B boot is 0.017 s shorter and no other load moved by more than 0.006 s. The Disc A intro runs 124.126 s from NEC logo to title (console 124.216 s), unchanged, and its largest scene-cut drift is 0.294 s (before 0.295 s). The Disc B scenario run matches 94.5% of the 2026-11-29 run's pictures in order. The unmatched stretches are the mode menu and the wrestler select, where the key presses land at other moments of those screens. The Toyota select screen restored from a saved state is pixel-identical to the 2026-11-29 build. Linux and Windows builds are clean apart from the existing warnings.

**Held for diagnostic disc D5.** D3 and D4 disagree on the memory costs. D3 timed one instruction a loop turn and D4 a run of 16, and the cost of each access depends on the instructions around it. D5 times loads, stores, port reads and port writes in context. Until it runs, the following keep their D3 values or stay stock.

- `pcfx.ram_wait_clocks`, `pcfx.ram_row_clocks`, `pcfx.rom_wait_clocks` and `pcfx.muldiv_extra_clocks`. D4's back-to-back loads and stores sit near stock, while its block copies (test 08) sit near the D3 values.
- The write costs of KRAM data (back to back 7.97 clocks with no cycle in use on the console, 2.81 here) and of HuC6261, HuC6270 and KING registers (5.71 on the console, 3.94 here).
- Floating point (ADDF.S 22.06, MULF.S 26.06, CVT.WS 8.06 and CVT.SW 14.12 clocks on the console, 6 to 9 here), MOVBSU (32.5 against 13.0), JMP [reg] (5.44 against 3.00) and the fetches with the cache off.
- Sprites a line away from the 256-dot setting, interrupt entry, KING status bit 14 after a SCSI bus reset and the drive's handshake rules.

D5's results and the changes made from them are in section 10.

## 10. Console-measured CPU, video, sound and drive timing from diagnostic disc D5 (2026-11-30)

A fifth diagnostic disc, D5, ran twice on the same PC-FX, captured as D4 was (S-Video through a RetroTINK 2X, 60 fps at 720x480 with sound). It follows up what D4 left open. It times loads, stores and port accesses in context, floating point by operand, MOVBSU, jumps and interrupt entry. It counts sprites a line at eleven horizontal settings and shows BG0 rotation, the RAINBOW hold and cellophane. It measures the LFO, ADPCM, the mixer and the CD drive. Its SCSI code follows the PC-FX BIOS's own sequence and sends REQUEST SENSE after every check condition, so every drive test ran on the console. The two runs agree to within 0.2 clock on every instruction figure and give the same sprite counts and drive check lines. The full findings, every figure beside Mednafen's, are in `docs/D5_CONSOLE.txt`.

The changes. Each has a setting whose old value restores the previous behaviour.

- **Floating point by operand** (`pcfx.fpu_operand_timing` 1, new). The console's time depends on the operands. ADDF.S and SUBF.S take 22 clocks, 21 when the exponents differ by more than 24, 28 when the signs make it a subtraction and 11 when the result or an operand is 0. MULF.S takes 26, or 10 with an operand of 0. CVT.WS takes 8, or 5 for 0 and 16 above 2^24. CVT.SW and TRNC.SW take 14 and 13, or 8 for 0 or a value of 2^23 or more. Mednafen charged 6 to 12 whatever the operands, near the bottom of the V810 manual's ranges.
- **MOVBSU** (`pcfx.movbsu_timing` 1, new). 32 clocks while source and destination each fit in one word, 41 for two words and 6.25 more for each word after that, 2 more when a bit offset is not 0. Mednafen charged by the bit (13 clocks for 8 bits, 97 for 256).
- **Interrupt entry** (`pcfx.irq_entry_clocks` 48, new). A timer interrupt with its handler adds 100.3 to 104.1 clocks to a run on the console and 54.4 before. 48 more clocks on entry bring it to 102.2.
- **Sprites a line from the line's timing** (`pcfx.vdc_sm_sprite_limit` 1, now a model). The sprite patterns a line are those that fit in the time the display leaves free on the line, (line - display - overhead) / time a pattern, at most 16. The line is 341.25 dots at the 5 MHz dot clock and 455 at 7 MHz, the display (HDW + 1) x 8 dots. The overhead is 20 dots in SM 0 to SM 2 and 12 in SM 3, and a pattern takes 4 dots in SM 0 and SM 1, 8 in SM 2 and 16 in SM 3. HDE, HSW and HDS make no difference. The rule fits all 44 cases of D5 test 06, D3 test 11 and D4 test 13. The D3 rule it replaces (8 and 4 in SM 2 and SM 3 at one horizontal setting, 16 elsewhere) fitted 24 of the 44.
- **PSG level** (`pcfx.psg_gain_db` 2.3, new). At full volumes the PSG sits 0.9 to 1.3 dB under CD-DA on the console (both runs, both passes) and 3.3 dB under before. 2.3 dB brings it to 1.0.
- **KING status bit 14 on a bus reset** (`pcfx.king_rst_irq` 1, new). A SCSI bus reset sets the SCSI block interrupt, KING status bit 14, until REG.07 is read (Hudson C6272_1). On the console the bit is set when a program starts, after the BIOS's last bus reset (D4 test 16 and D5 test 12: status 4050H, then 0007H after REG.07). Mednafen did not set it.
- **Unit attention after a bus reset** (`pcfx.cd_reset_unit_attention`, new, off by default since 2026-12-04). After a bus reset with RST held about 2.5 ms, the console's drive answered TEST UNIT READY with check condition, and REQUEST SENSE gave sense key 6, ASC 29H (power on or reset). After the BIOS's reset just before a program starts, RST set and cleared by two writes in a row, it answered with good status. With the setting on, the drive keeps a unit attention after a reset with RST held 25 microseconds or more (the SCSI-2 reset hold time), and answers every command but REQUEST SENSE and INQUIRY with check condition until REQUEST SENSE (SCSI-2 7.9). The BIOS and Queen of Queens send REQUEST SENSE after their resets. With it on, Tengai Makyo Karakuri Kakutouden (Far East of Eden) stops at a black screen after the BIOS loading screen, on the original disc and the English patch alike, and the log shows `Exception: ffffffb0 ffb0`. The game resets the bus with RST held 1.34 ms, sends INQUIRY and TEST UNIT READY, never sends REQUEST SENSE after the check condition, and repeats INQUIRY every 8 s without end. With it off the game boots and plays through, as it does on the console. Set it to 1 to run D4's drive tests as the console ran them.
- **Drive read-ahead** (`pcfx.cd_ahead_sectors` 120, new). After a read the console's drive goes on reading into its buffer. A read whose sectors are all in the buffer took 6 to 8 ms after 5 to 30 s idle, where Mednafen charged a seek and up to 3.9 s of spin-up (147 to 4047 ms). Reads 1 to 20 sectors on, 0.1 s after a read, took 1 to 5 ms. All 120 sectors of a read 2 s after a 1-sector read came from the buffer. The drive now reads ahead up to 120 sectors at the disc's rate, and a read whose sectors are all buffered takes no seek and no spin-up. While the drive is still reading ahead, a read a little further on waits for its sectors when that is sooner than a seek. CD-DA play stops the reading ahead and leaves the buffer as it is.
- **Short backward seeks** (seek table). A read 1 to 5 sectors behind the head took 110 to 123 ms on the console (172 once), 7 to 45 ms here. The backward seek table now starts at 110 ms (was 0). Queen of Queens makes no backward seek that short.

| D5 test, clocks unless stated | Console | Before (11-30, D4) | Now |
|---|---|---|---|
| 03 ADDF.S 1+1, 1+1/2^30, 1+(-1), 1.5-1.25 | 22.06, 21.06, 11.06, 28.06 | 9.00 each | 22.00, 21.00, 11.00, 28.00 |
| 03 MULF.S 1x1, 1.5x0 | 26.06-26.07, 10.06-10.07 | 8.00, 8.00 | 26.00, 10.00 |
| 03 CVT.WS 7, 0, 7FFFFFFFH | 8.06, 5.06, 16.06 | 6.00 each | 8.00, 5.00, 16.00 |
| 03 CVT.SW 7.0, 1E9; TRNC.SW -3.5 | 14.06-14.07, 8.06; 13.06 | 9.00, 9.00; 8.00 | 14.00, 8.00; 13.00 |
| 04 MOVBSU 8, 64, 256 bits | 32.46-32.52, 41.43-41.48, 78.81-78.87 | 13.01, 24.96, 96.97 | 31.99, 40.96, 78.98 |
| 04 MOVBSU 32, 256 bits at offsets 3/5 | 43.54-43.71, 86.43-86.54 | 24.96-25.02, 108.98 | 42.95-43.01, 86.95-87.01 |
| 05 Interrupt and handler, added to a run | 100.3-104.1 | 54.4 | 102.2 |
| 06 Sprite counts matching the console (of 44) | 44 | 24 | 44 |
| 18 PSG against CD-DA (dB) | -0.9 to -1.3 | -3.3 | -1.0 |
| 12 KING status at start | 4050H | 0050H | 4050H |
| 12 TEST UNIT READY after a bus reset | check condition, 6/29H/00H | good | check condition, 6/29H/00H |
| 13 Read 1 to 20 sectors on (ms) | 1 to 5 | 7 to 147 | 7 to 14 |
| 13 Read 1 to 5 sectors back (ms) | 110 to 123 (172 once) | 7 to 45 | 117 to 125 |
| 15 Read 10 sectors on after 5 to 30 s idle (ms) | 6 to 8 | 147 to 4047 | 7 |
| 20 Reads after 10 and 25 s idle (ms) | 6 to 8 | 147, 4047 | 7, 7 |

**Retail check (2026-11-30, D5).** Queen of Queens on the default settings against the console capture of section 6, measured as in section 7, with the key presses of the 2026-11-29 runs. Seconds.

| Load | Console | Before (11-30, D4) | Now | Error |
|---|---|---|---|---|
| Disc A boot | 11.484 | 11.567 | 11.567 | +0.083 |
| Disc B boot | 11.634 | 11.500 | 11.500 | -0.134 |
| Disc A title to menu | 1.616 | 1.656 | 1.653 | +0.037 |
| Disc B title to menu, 1st | 0.833 | 0.802 | 0.802 | -0.031 |
| Disc B title to menu, 2nd | 0.883 | 0.802 | 0.802 | -0.081 |
| Disc B Scenario start to intro | 2.533 | 2.440 | 2.448 | -0.085 |
| Disc B intro end to select | 1.367 | 1.320 | 1.320 | -0.047 |
| Disc A match load | 14.083 | 14.191 | 14.199 | +0.116 |
| Disc B match load | 10.717 | 10.848 | 10.714 | -0.003 |

Every load is within 0.134 s of the console, as before. The Disc B match load moved from 0.131 s long to 0.003 s short. One of its reads starts 20 sectors past the end of the read before it, 0.13 s later, and the drive, still reading ahead, reaches it in 2.5 ms where the seek table charged 140. No other load moved by more than 0.008 s, half a frame. Three of them include a spin-up, and their figures shift by that much with the spin-up normalisation and the frame steps of the measurement (the key presses land at other moments of the idle screens). With the unit attention on, as in this run, Queen of Queens meets it after each of its bus resets and sends REQUEST SENSE, which adds about 15 ms before its first read. The read lands inside the drive's reset delay either way, so no load changed. The Disc A intro runs 124.127 s from NEC logo to title (console 124.216 s, before 124.126 s). The Disc B scenario run matches 97.5% of the 2026-11-30 (D4) run's pictures in order, the unmatched stretches again being the mode menu and the wrestler select. The Toyota select screen restored from a saved state is pixel-identical to the D4 build. Linux and Windows builds are clean apart from the existing warnings.

**Measured and not changed.**

- Loads and stores in context (test 02). In straight-line code a load costs 3.3 to 3.4 clocks on the console and a store 1.3 to 1.7. In D3's form, a load once a loop turn, the same load costs 5.2. The D3 settings (`pcfx.ram_wait_clocks` 2, `ram_row_clocks` 2) charge 5.0 and 3.0, which fits the loop form (4.98 to 5.04) and D4's block copies. Stock would fit straight-line code and fall about 2 clocks short in loops. No single charge an access fits both, so the D3 values stay, as does `pcfx.muldiv_extra_clocks` 1 (MUL alone 13.13 on the console, 14.0 in D3's loop form).
- The KRAM data write with 2 NOPs after it (11.43 clocks on the console, 4.00 here, while back to back it costs 7.97). The NOPs after it wait for the write, which this build does not model.
- JR and JMP [reg] (3.94 to 5.94 clocks on the console, 3.00 here, more when the target is not word-aligned). This is the instruction fetch after a jump, which this build does not model, and a change would move every taken jump.
- The drive's handshake for data read by the CPU (455 clocks a byte on the console, 295 here). The BIOS reads data by DMA.
- The drive's delivery of buffered sectors (about 3.25 ms a sector on the console, 6.7 here) and the 140 to 146 ms the console waits before delivering 120 buffered sectors.
- The CD-DA commands. The console holds the status of a D8H play for 0.8 to 1.4 s, of a D8H seek within the audio for 0.1 to 0.5 s and of DAH and D9H for 4 to 7 ms, where Mednafen answers at once. The figures do not fit one rule from the seek tables. Queen of Queens sends no CD-DA command.
- The drive after a bus reset. TEST UNIT READY first comes back good after 1.8 to 1.9 s on the console, and data comes 2.7 to 3.3 s after the reset. Here the drive answers at once and delivers data 2.45 s after the reset (`pcfx.cd_reset_ms` 1920, fitted to the Queen of Queens loads after its own resets).
- MODE SELECT with PF set answered check condition on the console. Queen of Queens sends it with PF clear, which D5 did not test.
- The RAINBOW hold (test 08). D5's frame is synthetic data made for D4. The console decodes it to one band of grey blocks and Mednafen to the whole screen. Retail RAINBOW pictures decode as on the console (sections 1 and 4), and the HuC6271 has no surviving Hudson documentation.
- BG0 rotation outside the picture (test 07). Where the scaled 512 x 256 picture leaves part of the screen, the console shows a flat light grey and Mednafen repeats the picture. Hudson C6272_3 treats a point outside the main plane as outside the plane, and with REG.16 bit 0 set the sub plane repeats there instead (C6272_1). Mednafen repeats the main plane and draws no sub plane in rotation. D5 set neither REG.16 nor the sub plane, so a sub plane in rotation needs a test that sets one.

Tests 10 (LFO), 11 (ADPCM), 19 (RAINBOW hold through DMA), the picture of test 07 and the left half of 09 (cellophane over a HuC6270 tile) match Mednafen as it was.

**D4's drive failure, corrected.** Section 9 and `docs/D4_CONSOLE.txt` put D4's failed drive tests down to two rules found on a test-only copy of Mednafen. One had the drive ignore the acknowledge while REG.03 does not match the bus phase. The other was a unit attention after D4's bus reset. D5 test 12 read the disc with REG.03 left at 00H as D4 did, so the first rule is wrong. The second stands. D4 never sent REQUEST SENSE, so every command after its bus reset ended in check condition. D4 on this build with `pcfx.cd_reset_unit_attention` 1 gives every failed read of the console. It does not give the console's 220 time-outs, and what held each command there for D4's 2 s limit is not settled. `docs/D4_CONSOLE.txt` is corrected.

---

## Settings

All in `mednafen.cfg`, no rebuild needed:

```
pcfx.chroma_gain       0.5–2.0    colour purity, 1.0 = plain BT.601, default 0.96
pcfx.gamma             0.5–2.0    midtone depth, 1.0 = off, default 0.97
pcfx.ntsc              off | svideo | composite | rgb | monochrome
pcfx.ntsc.sharpness   -2.0–2.0    offset from preset; lower softens edges, default -0.20
pcfx.ntsc.resolution  -2.0–2.0    offset; lowering softens detail, raising above 0 does nothing, default -0.25
pcfx.ntsc.brightness  -1.0–1.0    offset; the filter costs ~5%, default 0.05 compensates
pcfx.ntsc.contrast    -1.0–1.0    offset
pcfx.ntsc.bleed       -2.0–2.0    offset
pcfx.ntsc.fringing    -2.0–2.0    offset
pcfx.ntsc.edge_lo      0–255      edge gate, no filtering below this contrast, default 14
pcfx.ntsc.edge_hi      0–255      edge gate, full filtering from this contrast, default 44
```

Drive, CPU, video and sound timing (sections 6 to 10). Defaults are the calibrated values:

```
pcfx.cd_seek_model          1      1 console-measured seek times (section 7), 0 scaled PC Engine curve
pcfx.cd_seek_scale          0.35   model 0: forward seek scale, 0 disables the seek delay
pcfx.cd_seek_floor_scale    -1     model 0: scale of the curve's same-spot value, negative uses cd_seek_scale
pcfx.cd_seek_scale_back     0.69   model 0: backward seek scale
pcfx.cd_buffer_kb           240    drive buffer, stock 64
pcfx.cd_resume_level_kb     28     restart level, stock 0
pcfx.cd_resume_ms           280    restart delay, stock 0
pcfx.cd_reset_ms            1920   delay after a drive reset, stock 0
pcfx.cd_spindown_s          10.5   idle time before the drive spins down
pcfx.cd_spinup_ms_per_s     300    spin-up delay per second of idle beyond that, stock 0
pcfx.cd_spinup_max_ms       3900   spin-up limit
pcfx.cd_sector_scale        1.0    sector delivery scale
pcfx.v810_flag_stall        1      V810 flag-use stall, stock 0
pcfx.kram_write_clocks      8      extra clocks per KRAM data-port write, stock 0
pcfx.king_io_clocks         0      extra clocks per KING port access other than a KRAM data access (section 9)
pcfx.kram_cost_model        1      1 KRAM access charged by K-BUS cycles in use (section 7), 0 fixed charges
pcfx.kbus_arbitration       1      1 a DMA and a RAINBOW transfer on one full bank lose the DMA's data (section 7)
pcfx.kbus_wait_clocks       34     kram_cost_model 0: clocks for a CPU KRAM access that waits
pcfx.king_plane_table       1      1 shows KING planes only in combinations the manual lists
pcfx.vdc_data_write_clocks  0      extra clocks per VDC data-port write
pcfx.ram_wait_clocks        2      extra clocks per work RAM data access (section 8), stock 0
pcfx.ram_row_clocks         2      clocks for a work RAM data access on a new DRAM row, stock 3
pcfx.rom_wait_clocks        1      extra clocks per BIOS ROM data access, stock 0
pcfx.vce_read_clocks        0      extra clocks per HuC6261 port read (section 9)
pcfx.vdc_write_pace         15     clocks from a HuC6270 VRAM write until it takes the next, stock 0
pcfx.vdc_read_pace          20     clocks from a HuC6270 VRAM read until the next word is ready (section 9), stock 0
pcfx.muldiv_extra_clocks    1      extra clocks per MUL and DIV, stock 0
pcfx.field_flag_blanking    0      1 clears the HuC6261 field flag in vertical blanking, which the console does not do (section 9)
pcfx.interlace_odd_262      1      odd interlaced field 262 lines, even 263 (section 9), stock 0
pcfx.vdc_sm_sprite_limit    1      HuC6270 sprites a line from the line's timing (section 10), stock 0 (16)
pcfx.satb_dma_clocks        1093   HuC6270 clocks a SATB DMA takes (section 9), stock 1024
pcfx.psg_lfo_write_block    1      PSG channel 2 waveform writes ignored while R09 is 80H or more, stock 0
pcfx.psg_volume_steps       1      PSG main volume and balance in even 3 dB steps, stock 0
pcfx.fpu_operand_timing     1      V810 floating-point times by operand (section 10), stock 0
pcfx.movbsu_timing          1      V810 MOVBSU time by length and bit offsets (section 10), stock 0
pcfx.irq_entry_clocks       48     extra V810 clocks on interrupt entry (section 10), stock 0
pcfx.psg_gain_db            2.3    PSG level against CD-DA and ADPCM in dB (section 10), stock 0
pcfx.king_rst_irq           1      a SCSI bus reset sets KING status bit 14 (section 10), stock 0
pcfx.cd_reset_unit_attention 0     unit attention after a bus reset held 25 us or more (section 10), stock 0
pcfx.cd_ahead_sectors       120    drive read-ahead in sectors (section 10), 0 none
```

An older cfg may still hold `pcfx.cd_seek_scale 0.5` or `0.6`, `pcfx.vdc_data_write_clocks 36` or `pcfx.king_io_clocks 14` (written by the 2026-11-28 build). A cfg written by the 2026-11-29 build holds `pcfx.king_io_clocks 8`, `pcfx.vce_read_clocks 1` and `pcfx.field_flag_blanking 1`. Set them to the values above, or delete the lines so the defaults apply. A cfg written by the 2026-11-30 (D4) build needs no change, as the settings of section 10 are new and take their defaults.

Test logs, set in the environment rather than the cfg: `PCFX_DRIVE_LOG=1` prints one line per drive command, reset and read (seek, reset delay, spin-up and idle time charged); `PCFX_LUMA_LOG=1` prints the mean brightness of each frame; `PCFX_PLANE_LOG=1` prints the KING microprogram, RAINBOW and bank state on each change. All three print to standard error.

Any NTSC mode other than `off` widens output from 256 to 602 pixels, so reduce `pcfx.xscale` to suit.

Settled values for an S-Video → RetroTink 2x → CRT reference:

```
pcfx.ntsc rgb
pcfx.ntsc.sharpness -0.20
pcfx.ntsc.resolution -0.25
pcfx.ntsc.brightness 0.05
pcfx.gamma 0.97
pcfx.chroma_gain 0.96
pcfx.scanlines 0
```

`rgb` rather than `svideo` because the RetroTink separates luma and chroma digitally, so the composite artifacts `svideo` simulates never occur in that chain. Scanlines off because a line-doubler fills every line.

**Two warnings.** Mednafen writes every setting back to the cfg on exit, including command-line flags — there is no temporary override. And an unset setting is stored as `name ` with a trailing space that *is* the value separator; stripping trailing whitespace globally makes thousands of lines unparseable.

---

## Files changed

```
mednafen/src/pcfx/king.cpp            colour matrix, gamma, NTSC hook, KRAM write cost
mednafen/src/pcfx/king.h              KRAM write cost
mednafen/src/pcfx/pcfx.cpp            setting registrations
mednafen/src/pcfx/rainbow.cpp         confetti repair, grey block fix
mednafen/src/pcfx/ntsc/               snes_ntsc (LGPL, Shay Green)
mednafen/src/pcfx/timer.cpp           timer zero flag
mednafen/src/pcfx/io-handler.inc      KRAM and VDC write costs
mednafen/src/pcfx/mem-handler.inc     KRAM write cost
mednafen/src/cdrom/scsicd.cpp         seek latency, drive read-ahead, reset and spin-down
mednafen/src/hw_cpu/v810/v810_cpu.cpp, v810_cpu.h, v810_oploop.inc
                                      V810 flag-use stall, MUL and DIV clocks (PC-FX only)
mednafen/src/hw_video/huc6270/vdc.cpp, vdc.h
                                      sprite limits from the line's timing (PC-FX only)
```

Section 8 also changes `pcfx.cpp` (work RAM cost, VRAM write pace), `mem-handler.inc` (BIOS ROM cost), `io-handler.inc` (HuC6261 read cost) and `king.cpp` (field flag).

Section 9 changes `pcfx.cpp`, `io-handler.inc` and `mem-handler.inc` (VRAM read pace, settings), `king.cpp` and `king.h` (KRAM read table, odd interlaced field), `huc6270/vdc.cpp` and `vdc.h` (SATB DMA length, PC-FX only), `hw_sound/pce_psg/pce_psg.cpp` and `pce_psg.h` (channel 2 write block, volume steps, PC-FX only) and `soundbox.cpp`.

Section 10 changes `hw_cpu/v810/v810_cpu.cpp`, `v810_cpu.h` and `v810_oploop.inc` (floating point, MOVBSU, interrupt entry, off unless the PC-FX sets them), `huc6270/vdc.cpp` and `vdc.h` (sprite limit from the line's timing), `king.cpp` and `king.h` (line length for the sprite limit, KING status bit 14, the drive's clock at a bus reset), `cdrom/scsicd.cpp` (unit attention, read-ahead, backward seek table, PC-FX only), `soundbox.cpp` (PSG level) and `pcfx.cpp` (settings).

Everything else is stock. `snes_ntsc` is `#include`d into `king.cpp` rather than compiled separately, so **no build-system change is needed** — the CI runs `configure` and `make` without `autoreconf`, and a `Makefile.am` edit would be silently ignored.

Build exactly as upstream: see `README_linux_compile.md`, `README_Windows_compile.md`, `README_macOS_compile.md`. `build_windows.sh` cross-compiles the Windows binary on Linux using the same Fedora container recipe the CI uses.

---

## What was ruled out

Recorded so nobody re-treads it.

**Grey blocks — eleven failed attempts before the cause was found.** Per-strip quantizer reset wrecked the BIOS logo (the base table is zero until the first 0xFF block). Resetting or restoring the quantizer on null runs destroyed every RAINBOW-decoded still, because stills are full of null runs. Y-only strip-local rescales posterised the BIOS logo, proving quantizer carry across strips is mandatory. Rounding changes, scaling changes, int16-overflow theories — all tested, all disproven. The lesson: **null runs must not touch the quantizer, and carry across strips is mandatory.** The answer came from reading the unread bitstream directly, not from more theorising.

**Global speed drift (~1s over a two-minute FMV).** Measured the core directly: it reports 358,994.1 master cycles per frame against an ideal of 358,995 (263 lines × 1365) — three parts per million, 0.0004s over two minutes. Master clock correct at 21477272.72. Audio resampler tolerance 9×10⁻⁷. FMV advance divisor matches hardware. The core clock is not the cause. **Update, November 2026:** for this game the FMV shortfall turned out to be the CD drive model, not pacing. The Disc A intro was 2.1 s short of hardware in stock Mednafen and is now 0.16 s short (section 6).

**Washed-out blue on VDC menu text.** Deliberately left alone. The blue channel is already pinned at 254; the text reads pale because red and green are also high. Chroma gain cannot reach it. Candidates — the 4-bit palette chroma expansion reaching only 88% of full range, Y read too wide, or the palette format not being Y:8/U:4/V:4 — are indistinguishable without a hardware reference. The palette path feeds every VDC layer in every PC-FX game, so changing it on a guess is high blast radius with no oracle.

**Block-boundary over-read.** `bits_bytes_left` counts physical bytes, but the fetch decrements by one while consuming two on a stuffed 0xFF pair. 18.6% of strips over-read by up to 15 bytes. Charging the stuffed byte takes it to zero — but output is byte-identical everywhere testable, so it was not shipped. Noted for anyone working on the starvation path.

---

## Documentation

- `docs/MEDNAFEN_QoQ_CHANGE_LOG.txt` — the full record: every fix, every measurement, every rejected approach
- `docs/D4_CONSOLE.txt`, diagnostic disc D4 on the console with every figure beside Mednafen's and the cause of its drive failure
- `docs/D5_CONSOLE.txt`, diagnostic disc D5 on the console with every figure beside Mednafen's before and after the changes of section 10
- `docs/PCFX_QoQ_HARDWARE_CALIBRATION_REPORT.txt` — the timing calibration against the hardware capture: method, fits, final checks
- `docs/RAINBOW_trailing_rescale_bug.txt` — the grey block bug written up for other developers
- `docs/RAINBOW_probe_howto.txt` — reproduce the grey block finding from any build in ten minutes
- `docs/QoQ_PATCH_TECHNICAL_RECORD.txt` — the game side: font offsets, text structure, the results-screen kanji

---

## Licence

Mednafen is GPL-2, © Mednafen Team. `snes_ntsc` is LGPL, © 2006-2007 Shay Green. The PC Engine CD seek model in `seektime_pce.h`, which the seek latency builds on, is © 2022 Dave Shadoff. The V810 flag-use stall and the timer zero flag fix are ported from Sauce's (gameblabla) [PCFXemu](https://github.com/gameblabla/pcfxemu), commits cc3ab0b and 5b28a36; the stall timing is David Shadoff's hardware measurement. PC-FX modifications are offered under the same terms as the code they modify.

— Paul Daniel
