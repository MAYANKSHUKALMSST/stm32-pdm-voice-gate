import sys
import time
import threading
import collections
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import matplotlib.patches as mpatches
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

# ── 1. Find symbol addresses from ELF ────────────────────────────────────────
elf_path = r"STM32CubeIDE\Debug\STM32F407G.elf"
symbols  = {"graph_data": None, "graph_floor": None}

try:
    with open(elf_path, 'rb') as f:
        elf    = ELFFile(f)
        symtab = elf.get_section_by_name('.symtab')
        if symtab:
            for sym in symtab.iter_symbols():
                if sym.name in symbols:
                    symbols[sym.name] = sym['st_value']
except Exception as e:
    print(f"Error reading ELF: {e}")
    sys.exit(1)

for name, addr in symbols.items():
    if addr is None:
        print(f"Could not find '{name}' in ELF. Did you build the project?")
        sys.exit(1)
    print(f"  {name} @ 0x{addr:08X}")

# ── 2. Connect to ST-LINK ─────────────────────────────────────────────────────
print("\nConnecting to ST-LINK...")
try:
    session = ConnectHelper.session_with_chosen_probe(target_override="stm32f407vg")
    session.open()
except Exception as e:
    print(f"\n[ERROR] {e}")
    print("=> Click RED SQUARE (Terminate) in STM32CubeIDE first!\n")
    sys.exit(1)

target = session.board.target

import pyocd.core.target
if target.get_state() == pyocd.core.target.Target.State.HALTED:
    print("Board halted — resuming...")
    target.resume()

print("Connected! Starting live plot...\n")

# ── 3. Shared buffers ─────────────────────────────────────────────────────────
N       = 600           # samples shown
buf_sig = collections.deque([0] * N, maxlen=N)   # gated audio
buf_nfl = collections.deque([0] * N, maxlen=N)   # noise floor (diagnostic)
lock    = threading.Lock()
running = True

# ── 4. Reader thread ──────────────────────────────────────────────────────────
def reader():
    while running:
        try:
            # Read both 16-bit variables in one burst (adjacent addresses possible,
            # but read separately to keep it simple and correct)
            sig = target.read16(symbols["graph_data"])
            nfl = target.read16(symbols["graph_floor"])

            # Convert to signed 16-bit
            if sig > 32767: sig -= 65536
            # graph_floor is stored as uint16 (masked with 0x7FFF in firmware)
            nfl = nfl & 0x7FFF

            with lock:
                buf_sig.append(sig)
                buf_nfl.append(nfl)
        except Exception as e:
            print("Read error:", e)
            time.sleep(0.05)

t = threading.Thread(target=reader, daemon=True)
t.start()

# ── 5. Plot setup ─────────────────────────────────────────────────────────────
BG      = '#1e1e2e'
PANEL   = '#181825'
TEXT    = '#cdd6f4'
BLUE    = '#89b4fa'
GREEN   = '#a6e3a1'
RED     = '#f38ba8'
GRAY    = '#45475a'

fig, (ax_sig, ax_nfl) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
fig.patch.set_facecolor(BG)
fig.canvas.manager.set_window_title('Live Audio — STM32F407G MP45DT02')

x = list(range(N))

for ax in (ax_sig, ax_nfl):
    ax.set_facecolor(PANEL)
    ax.tick_params(colors=TEXT)
    ax.title.set_color(TEXT)
    ax.xaxis.label.set_color(TEXT)
    ax.yaxis.label.set_color(TEXT)
    for sp in ax.spines.values():
        sp.set_edgecolor(GRAY)
    ax.grid(True, color=GRAY, linewidth=0.4, alpha=0.6)

# Audio waveform
line_sig, = ax_sig.plot(x, list(buf_sig), color=BLUE, linewidth=1.0)
ax_sig.set_ylim(-32768, 32767)
ax_sig.set_title("🎤  Gated Audio  (graph_data) — flat = gate closed / noise suppressed", fontsize=11)
ax_sig.set_ylabel("Amplitude (int16)", color=TEXT)
ax_sig.axhline(0, color=GRAY, linewidth=0.6)

# Gate-open indicator band (±1000 = clearly open)
ax_sig.axhspan(-500, 500, color=RED, alpha=0.08, label="gate closed zone")

# Noise floor
line_nfl, = ax_nfl.plot(x, list(buf_nfl), color=GREEN, linewidth=1.0)
ax_nfl.set_ylim(0, 5000)
ax_nfl.set_title("📊  Adaptive Noise Floor  (graph_floor) — lower = better SNR", fontsize=11)
ax_nfl.set_ylabel("Energy (a.u.)", color=TEXT)
ax_nfl.set_xlabel("Samples (newest → right)", color=TEXT)

# Legend
patch_gate = mpatches.Patch(color=RED,   alpha=0.4, label="Gate closed (silence suppressed)")
patch_nfl  = mpatches.Patch(color=GREEN, alpha=0.8, label="Noise floor estimate")
ax_sig.legend(handles=[patch_gate], loc='upper right',
              facecolor=PANEL, edgecolor=GRAY, labelcolor=TEXT, fontsize=9)
ax_nfl.legend(handles=[patch_nfl], loc='upper right',
              facecolor=PANEL, edgecolor=GRAY, labelcolor=TEXT, fontsize=9)

status_text = ax_sig.text(0.01, 0.92, "", transform=ax_sig.transAxes,
                           color=TEXT, fontsize=10, va='top')

# ── 6. Animation ──────────────────────────────────────────────────────────────
def update(_frame):
    with lock:
        y_sig = list(buf_sig)
        y_nfl = list(buf_nfl)

    line_sig.set_ydata(y_sig)
    line_nfl.set_ydata(y_nfl)

    # Live status label
    cur = y_sig[-1]
    nfl = y_nfl[-1]
    if abs(cur) > 500:
        status_text.set_text(f"🔊 SPEAKING  |  amp={cur:+d}")
        status_text.set_color(BLUE)
    else:
        status_text.set_text(f"🔇 Silent (gate closed)  |  noise floor ≈ {nfl}")
        status_text.set_color(RED)

    return line_sig, line_nfl, status_text

ani = animation.FuncAnimation(fig, update, interval=30,
                               blit=True, cache_frame_data=False)

plt.tight_layout(h_pad=1.5)
try:
    plt.show()
finally:
    running = False
    session.close()
    print("Disconnected.")
