# stm32-pdm-voice-gate

> **MP45DT02 PDM Microphone → CIC Decimation → Adaptive Noise Gate → CS43L22 DAC**  
> Real-time voice processing firmware for the **STM32F407G-DISC1** board, featuring a soft-knee noise gate, AGC, VAD, and a Python live visualizer over SWD via pyOCD.

---

## ✨ Features

| Feature | Details |
|---|---|
| **PDM → PCM Decimation** | 3rd-order CIC filter, 16× decimation, 8 kHz I2S → 16 kHz PCM |
| **DC Removal** | Fast Q5 IIR high-pass filter (~80 Hz cut-off) eliminates mic bias & AC hum |
| **Automatic Gain Control (AGC)** | Dynamically normalises whispers and shouts to a consistent output level |
| **Soft-Knee Noise Gate** | Continuous expander driven by an adaptive noise-floor estimate — no oscillation |
| **Voice Activity Detection (VAD)** | Zero-Crossing Rate gating rejects fan/HVAC noise from triggering the gate |
| **Pre-emphasis** | Mild treble boost (y[n] = x[n] − 0.25·x[n−1]) improves speech intelligibility |
| **Acoustic Feedback Suppression** | Vibrato/pitch-shifting delay line prevents microphone→speaker howling |
| **CS43L22 DAC Driver** | Full I²C initialisation: headphone out, +6 dB master volume, beep disabled |
| **Live Python Visualiser** | Reads `graph_data` & `graph_floor` over SWD via pyOCD — animated dual-panel plot |
| **Diagnostic CLI** | `diag.py` tabular real-time readout of audio amplitude & noise floor |

---

## 🗂️ Project Structure

```
STM32F407G/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── stm32f4xx_hal_conf.h
│   │   └── stm32f4xx_it.h
│   └── Src/
│       ├── main.c              ← All DSP logic lives here
│       ├── stm32f4xx_hal_msp.c
│       ├── stm32f4xx_it.c
│       └── system_stm32f4xx.c
├── Drivers/                    ← STM32 HAL + CMSIS (auto-generated)
├── Middlewares/                ← USB Host middleware (auto-generated)
├── USB_HOST/
├── STM32CubeIDE/               ← IDE project & build output
├── STM32F407G.ioc              ← CubeMX pin/clock configuration
├── plot_audio.py               ← Live dual-panel audio visualiser
├── diag.py                     ← CLI diagnostic readout
├── open_project.bat            ← One-click STM32CubeIDE launcher
├── run_plot.bat                ← One-click plot launcher
└── .gitignore
```

---

## 🔧 Hardware

| Component | Part |
|---|---|
| MCU Board | **STM32F407G-DISC1** (STM32F407VGTx @ 168 MHz) |
| PDM Microphone | **MP45DT02** (on-board, connected to I2S2 / PB10 CLK, PC3 DATA) |
| Audio DAC | **CS43L22** (on-board, I²C1 + I2S3 + MCLK on PC7) |
| Debugger | **ST-LINK v2** (on-board, used by pyOCD for live memory reads) |

### Pin Mapping (auto-configured by CubeMX)

| Signal | Pin | Peripheral |
|---|---|---|
| PDM CLK (mic) | PB10 | I2S2 CK |
| PDM DATA (mic) | PC3 | I2S2 SD |
| I2S3 MCK | PC7 | I2S3 MCK |
| I2S3 CK | PC10 | I2S3 CK |
| I2S3 SD | PC12 | I2S3 SD |
| I2S3 WS | PA4 | I2S3 WS |
| Audio RESET | PD4 | GPIO |
| DAC I²C SCL | PB6 | I2C1 |
| DAC I²C SDA | PB9 | I2C1 |

---

## ⚙️ DSP Pipeline

```
MP45DT02 PDM stream (1.024 MHz bit clock via I2S2 @ 8 kHz)
        │
        ▼  DMA (64k half-words/sec, circular)
┌───────────────┐
│  CIC Filter   │  3rd-order integrator + comb, R=16
│  (x16 decim.) │  12-bit resolution, 16 kHz output
└───────┬───────┘
        │
        ▼
┌───────────────┐
│  DC Removal   │  Fast Q5 IIR HPF, ~80 Hz cut-off
│  (HPF ~80Hz)  │  Removes mic bias, breath pops, AC hum
└───────┬───────┘
        │
        ▼
┌───────────────┐
│     AGC       │  Target energy = 3,000,000 (Q8 multiplier)
│  (auto gain)  │  Boost 2× – 200×, smoothed TC ≈ 128 ms
└───────┬───────┘
        │
        ▼
┌───────────────┐
│  Pre-emphasis │  y[n] = x[n] − 0.25·x[n−1] (treble boost)
│  + 2nd-order  │  2-stage IIR LPF to cut ultra-HF hiss
│     LPF       │
└───────┬───────┘
        │
        ▼
┌───────────────────────────────────────┐
│   Soft-Knee Noise Gate (Expander)     │
│                                       │
│  Adaptive noise floor (IIR, TC≈1 s)  │
│  Energy envelope (instant attack,     │
│    256 ms decay)                      │
│  VAD via Zero-Crossing Rate           │
│  SNR thresholds: close=1×, open=2×   │
│  gate_q8: 0 (mute) → 256 (full pass) │
└───────┬───────────────────────────────┘
        │
        ▼
┌───────────────────────────────────────┐
│  Acoustic Feedback Suppression (AFC)  │
│  Vibrato pitch-shift delay 50–150 smp │
│  ~5 Hz modulation — kills resonance   │
└───────┬───────────────────────────────┘
        │
        ▼
   CS43L22 DAC (I2S3 @ 16 kHz, +6 dB hardware volume)
   Headphone output, Speaker OFF
```

---

## 🚀 Getting Started

### Prerequisites

- **STM32CubeIDE** (≥ 1.14) — [Download](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Python 3.9+** with the following packages:

```bash
pip install pyocd pyelftools matplotlib
```

- ST-LINK USB driver installed (comes with CubeIDE)

---

### 1 — Build the Firmware

```bash
# Option A: double-click the launcher
open_project.bat

# Option B: open STM32CubeIDE manually
# Import → Existing Projects → select this folder
# Build → Debug configuration
```

The ELF file is output to `STM32CubeIDE/Debug/STM32F407G.elf`.

---

### 2 — Flash & Run

In **STM32CubeIDE**:

1. Connect the board via USB (ST-LINK port).
2. **Run → Debug** (F11) to flash and halt at `main()`.
3. **Run → Resume** (F8) to start the audio pipeline.

> **Important:** The Python tools connect to the running target via pyOCD.  
> You must **Resume** (not halt) the MCU before running Python scripts.

---

### 3 — Live Visualiser

```bash
python plot_audio.py
# or double-click:
run_plot.bat
```

Two animated panels appear:

| Panel | Variable | Description |
|---|---|---|
| Top | `graph_data` | Gated audio waveform — flat when silent, waveform when speaking |
| Bottom | `graph_floor` | Adaptive noise floor — lower = better SNR |

A status label shows **🔊 SPEAKING** or **🔇 Silent** in real time.

---

### 4 — CLI Diagnostic

```bash
python diag.py
```

Prints a live table:

```
  TIME   |   graph_data |  graph_floor | STATUS
-------------------------------------------------------
10:42:03 |          +47 |          312 | silent   ---
10:42:03 |        -8821 |          318 | SPEAKING ***
```

Press `Ctrl+C` to stop.

---

## 🎛️ Tuning the Noise Gate

All gate parameters are `#define` constants at the top of [`Core/Src/main.c`](Core/Src/main.c):

| Constant | Default | Effect |
|---|---|---|
| `GATE_SNR_OPEN` | `2` | Energy must exceed `2×` noise floor to fully open |
| `GATE_SNR_CLOSE` | `1` | Gate fully closes at `1×` noise floor (ambient) |
| `GATE_ABS_OPEN_MIN` | `50` | Absolute open threshold (prevents false-opens in silence) |
| `GATE_ABS_CLOSE_MIN` | `20` | Absolute close threshold |
| `GATE_ATTACK_STEP` | `256` | Gate opens in 1 chunk (~16 ms) — instant |
| `GATE_RELEASE_STEP` | `4` | Gate closes slowly (~1 s tail) |

> **Tip:** Increase `GATE_SNR_OPEN` to `3` in noisy environments. Decrease to `1.5` for quiet rooms or whispered speech.

---

## 🔬 Advanced: Acoustic Echo Cancellation (AEC)

The firmware contains a complete **NLMS adaptive filter** AEC implementation (256 taps) that is currently **disabled** (`#if 0` block in `main.c`).

To enable it:
1. Enable the synthetic siren generator (`#if 0` → `#if 1` in Phase 4.1).
2. Enable the AEC block (`#if 0` → `#if 1` in Phase 4.3).
3. Switch the output to play the siren (Phase 4 Step 8 toggle).

This demonstrates real-time acoustic echo cancellation: the microphone hears the speaker playing a siren, the NLMS filter learns the room acoustics, and the error signal is an echo-free mic input.

---

## 📦 Dependencies

### Firmware

| Library | Source |
|---|---|
| STM32 HAL | STMicroelectronics (auto-generated by CubeMX) |
| CMSIS | ARM / STMicroelectronics |
| USB Host Middleware | STMicroelectronics |

### Python Host Tools

| Package | Purpose |
|---|---|
| `pyocd` | SWD/JTAG connection to ST-LINK, live memory reads |
| `pyelftools` | Parse the ELF symbol table to find variable addresses |
| `matplotlib` | Animated real-time plot |

---

## 📄 License

Firmware HAL/middleware files are provided under STMicroelectronics' standard license (see `LICENSE` in HAL source files). All custom DSP code (`Core/Src/main.c`) and Python tools are released under the **MIT License**.

---

## 🙏 Acknowledgements

- STMicroelectronics for STM32CubeMX / HAL / BSP
- [pyOCD](https://github.com/pyocd/pyOCD) for the excellent open-source debug probe support
- [pyelftools](https://github.com/eliben/pyelftools) for ELF parsing
