"""Load the probe into K64F SRAM through OpenSDA. No flash operations."""
import argparse
import time
from pathlib import Path
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

p = argparse.ArgumentParser()
p.add_argument("mode", choices=["scan", "imu", "shield"])
p.add_argument("--bus", type=int, choices=[0,1], default=1)
p.add_argument("--motor", type=int, choices=[0,1], default=1)
p.add_argument("--seconds", type=int, default=600)
p.add_argument("--elf", default="/tmp/botdiag/k.elf")
a = p.parse_args()
with Path(a.elf).open("rb") as f:
    elf = ELFFile(f)
    entry = elf.header.e_entry
    blocks = [(s.header.sh_addr, s.data()) for s in elf.iter_sections()
              if s.name in (".text", ".rodata")]
assert 0x20000000 <= entry < 0x20008000
assert all(0x20000000 <= addr and addr+len(b) < 0x20020000 for addr,b in blocks)
session = ConnectHelper.session_with_chosen_probe(
    unique_id="02400201C3463E7E3EB8C3C6", target_override="k64f",
    options={"auto_unlock":False, "connect_mode":"attach", "resume_on_disconnect":False,
             "frequency":1000000, "cache.enable_memory":False})
if session is None:
    raise SystemExit("K64F probe missing")
with session:
    t = session.target
    t.reset_and_halt()
    args = [0]*38
    args[0] = ["scan","imu","shield"].index(a.mode)
    args[1],args[30] = a.bus,a.motor
    for addr,b in blocks:
        t.write_memory_block8(addr,list(b))
        assert bytes(t.read_memory_block8(addr,len(b)))==b
    t.write_memory_block32(0x20008000,args)
    t.write_core_register("sp",0x2002fff0)
    t.write_core_register("xpsr",0x01000000)
    t.write_core_register("pc",entry)
    t.resume()
    try:
        time.sleep(.7)
        def read():
            return t.read_memory_block32(0x20008000,38)
        r=read()
        print("mode",a.mode,"bus",a.bus,"motor",a.motor,"divider",hex(r[2]),"stage",r[3])
        for bus in range(2):
            print("I2C",bus, {hex(addr):hex(r[16+7*bus+j]) for j,addr in
                               enumerate([28,29,30,31,32,33,96])})
        if r[3] != (1 if a.mode=="scan" else 2):
            print("pc",hex(t.read_core_register("pc")),"CFSR",hex(t.read32(0xe000ed28)),r)
            raise SystemExit("Startup incomplete")
        if a.mode != 'scan':
            start=time.monotonic()
            print("sec loops errors firstAt firstCode accel gyro freshA freshG wrongA wrongG writes maxCycles wrongMode ax ay az gx gy gz")
            for i in range(a.seconds+1):
                time.sleep(max(0,start+i-time.monotonic()))
                r=read()
                print(round(time.monotonic()-start,3),*r[4:16],r[31],
                      *[x-65536 if x>=32768 else x for x in r[32:38]],flush=True)
    finally:
        t.halt()
