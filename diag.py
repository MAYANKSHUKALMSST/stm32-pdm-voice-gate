import sys, time
sys.stdout.reconfigure(encoding='utf-8', errors='replace')
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
import pyocd.core.target

elf_path = r"STM32CubeIDE\Debug\STM32F407G.elf"
symbols  = {"graph_data": None, "graph_floor": None}

with open(elf_path, 'rb') as f:
    elf = ELFFile(f)
    symtab = elf.get_section_by_name('.symtab')
    for sym in symtab.iter_symbols():
        if sym.name in symbols:
            symbols[sym.name] = sym['st_value']

for name, addr in symbols.items():
    if addr is None:
        print(f"ERROR: '{name}' not found in ELF"); sys.exit(1)
    print(f"  {name} @ 0x{addr:08X}")

session = ConnectHelper.session_with_chosen_probe(target_override="stm32f407vg")
session.open()
target = session.board.target
if target.get_state() == pyocd.core.target.Target.State.HALTED:
    target.resume()

print("\n[Reading... press Ctrl+C to stop]\n")
print(f"{'TIME':>6} | {'graph_data':>12} | {'graph_floor':>12} | STATUS")
print("-" * 55)

try:
    while True:
        sig = target.read16(symbols["graph_data"])
        nfl = target.read16(symbols["graph_floor"])
        if sig > 32767: sig -= 65536
        nfl = nfl & 0x7FFF

        status = "SPEAKING ***" if abs(sig) > 500 else "silent   ---"
        t = time.strftime("%H:%M:%S")
        print(f"{t} | {sig:>12} | {nfl:>12} | {status}")
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    session.close()
    print("\nDone.")
