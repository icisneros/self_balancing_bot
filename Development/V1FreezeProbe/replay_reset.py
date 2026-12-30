"""Replay the resident AVR FIFO reset with mocked I2C boundaries. No board access."""
import hashlib
from pathlib import Path
import sys

SHA256 = "617aa61200600a3caa0bfce259ad9d912b67b52c102c89130efadffdf0a2d959"


def replay(image, received):
    """Execute just the taken path for this image. Return the requested write.

    Start at the reset wrapper, mock devAddr as 0x68. Model Y+1 as a single
    stack byte. The read stub either stores one byte or returns zero without
    storing. Stop at entry to writeByte, before any simulated device response.
    """
    r = [None] * 32
    r[1] = 0  # AVR-GCC zero register
    pc = 0x1D2C
    for _ in range(80):
        op = int.from_bytes(image[pc:pc+2], 'little')
        pc += 2
        d = (op >> 4) & 31
        s = (op & 15) | ((op >> 5) & 16)
        if op >> 12 == 0xE:  # LDI
            r[d | 16] = ((op >> 4) & 0xF0) | (op & 15)
        elif op == 0x9180:  # LDS r24, devAddr
            r[24] = 0x68
            pc += 2
        elif op == 0x940C:  # JMP (low flash)
            pc = 2 * int.from_bytes(image[pc:pc+2], 'little')
        elif op & 0xFE0F == 0x920F:  # PUSH, last push becomes Y+1
            slot = r[d]
        elif op in (0xB7CD, 0xB7DE, 0x019E, 0x5F2F, 0x4F3F):
            continue  # Y = SP, r19:r18 = Y+1, represented by slot
        elif op & 0xFC00 == 0x2C00:
            r[d] = r[s]
        elif op == 0x940E:
            target = 2 * int.from_bytes(image[pc:pc+2], 'little')
            pc += 2
            if target == 0x12AC:
                return r[24], r[22], r[20]
            if target != 0x12CC or (r[24], r[22], r[20]) != (0x68, 0x6A, 1):
                raise ValueError('Unexpected read')
            if received is not None:
                slot = received
            r[24] = int(received is not None)
        elif op == 0x8199:
            r[25] = slot
        elif op == 0x20CC:  # AND r12, r12
            zero = r[12] == 0
        elif op == 0xF041:  # BREQ
            if zero:
                pc += 16
        elif op == 0xC001:
            pc += 2
        elif op == 0x0F44:
            r[20] = (r[20] * 2) & 255
        elif op == 0x94DA:
            r[13] = (r[13] - 1) & 255
        elif op == 0xF7EA:
            if r[13] < 128:
                pc -= 6
        elif op == 0x2B49:
            r[20] |= r[25]
        elif op == 0xC009:
            pc += 18
        elif op == 0x8349:
            slot = r[20]
        else:
            raise ValueError(f'Unsupported instruction {op:04x} at {pc-2:04x}')
    raise ValueError('No write reached')


if __name__ == '__main__':
    image = Path(sys.argv[1]).read_bytes()
    if hashlib.sha256(image).hexdigest() != SHA256:
        sys.exit('Expected the archived run 0 resident image')
    for b in range(256):
        if replay(image, b) != (0x68, 0x6A, b | 4):
            sys.exit(f'Unexpected write for input {b}')
    print('Verified all 256 single-byte inputs')
    for b in (0xC0, None):
        address, register, value = replay(image, b)
        print(f'read {b if b is None else hex(b)} -> write {value:#04x} '
              f'to {address:#04x} register {register:#04x}')
