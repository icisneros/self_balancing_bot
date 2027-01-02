"""Load the bench image via OpenSDA SWD. This resets the target and writes SRAM only."""
import argparse
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

RAM = 0x20000000
FLAGS = 0x20008000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path,
                        default=Path(__file__).resolve().parent / ".build/bench.elf")
    parser.add_argument("--probe", help="OpenSDA probe unique ID if several are connected")
    parser.add_argument("--enable-jog", action="store_true",
                        help="Enable outputs on a qualified, isolated motor bench fixture")
    args = parser.parse_args()
    with args.elf.open("rb") as image:
        elf = ELFFile(image)
        entry = elf.header.e_entry
        sections = [(section.header.sh_addr, section.data()) for section in elf.iter_sections()
                    if section.name in (".text", ".rodata")]
    if not RAM <= entry < FLAGS or not sections or any(
            not RAM <= addr <= FLAGS - len(data) for addr, data in sections):
        parser.error("Bench firmware image is outside the reserved SRAM range")

    session = ConnectHelper.session_with_chosen_probe(
        unique_id=args.probe, target_override="k64f",
        options={"auto_unlock": False, "connect_mode": "attach", "resume_on_disconnect": True,
                 "frequency": 1000000, "cache.enable_memory": False}, blocking=False)
    if session is None:
        raise SystemExit("No OpenSDA debug probe found.")
    with session:
        target = session.target
        target.reset_and_halt()
        for addr, data in sections:
            target.write_memory_block8(addr, list(data))
            if bytes(target.read_memory_block8(addr, len(data))) != data:
                raise RuntimeError(f"SRAM verification failed at {addr:#x}")
        target.write32(FLAGS, 0x4a4f4731 if args.enable_jog else 0)
        target.write_core_register("sp", 0x2002fff0)
        target.write_core_register("xpsr", 0x01000000)
        target.write_core_register("pc", entry)
        target.resume()
    print("Bench firmware running in SRAM. Open the J26 virtual serial port at 115200 baud.")


if __name__ == "__main__":
    main()
