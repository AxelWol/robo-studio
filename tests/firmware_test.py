"""Runs firmware.bin in a small ATmega2560 emulator and checks protocol, limits, speed cap and servo timing.
Usage: python3 tests/firmware_test.py [firmware.bin]"""
import pathlib, sys

ROM = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else pathlib.Path(__file__).parent.parent / "firmware.bin").read_bytes()
W = [ROM[i] | ROM[i + 1] << 8 for i in range(0, len(ROM), 2)]
MS = 16000  # cycles
BYTE = 4160  # one byte on the wire at 38462 baud
LO, HI = [1088, 1397, 1088, 1088, 1088, 1294], [4800, 4491, 4800, 4800, 4800, 2593]
PINS = [(0x25, 5), (0x25, 4), (0x102, 6), (0x102, 3), (0x2E, 3), (0x2E, 5)]


class Mcu:
    def __init__(s):
        s.r, s.m, s.pc, s.sp = [0] * 32, [0] * 0x2200, 0, 0x21FF
        s.C = s.Z = s.N = s.V = 0
        s.t = 0
        s.rxq, s.rx, s.lost = [], [], 0   # bytes on the wire (arrival time, value), receive buffer
        s.tx, s.shift_end, s.hold = [], 0, None
        s.rise, s.pulses = {}, []

    def host(s, data):
        t = max(s.t, s.rxq[-1][0] if s.rxq else 0)
        for b in data:
            t += BYTE
            s.rxq.append((t, b))

    def uart(s):
        while s.rxq and s.rxq[0][0] <= s.t:
            b = s.rxq.pop(0)[1]
            # Two buffered bytes, and a third waits in the shift register until the next one completes.
            if len(s.rx) < 3: s.rx.append(b)
            else: s.lost += 1
        if s.hold is not None and s.t >= s.shift_end:
            s.tx.append((s.shift_end + BYTE, s.hold)); s.shift_end += BYTE; s.hold = None

    def read(s, a):
        if a == 0xC0: s.uart(); return (0x80 if s.rx else 0) | (0x20 if s.hold is None else 0)
        if a == 0xC6: s.uart(); return s.rx.pop(0) if s.rx else 0
        if a == 0x94: s.latch = s.t // 8 & 0xFFFF; return s.latch & 255
        if a == 0x95: return s.latch >> 8
        return s.m[a]

    def write(s, a, v):
        if a == 0xC6:
            s.uart()
            if s.hold is not None: raise SystemExit("FAIL: UART overwritten")
            if s.t >= s.shift_end: s.shift_end = s.t + BYTE; s.tx.append((s.shift_end, v))
            else: s.hold = v
            return
        for j, (p, b) in enumerate(PINS):
            if a == p and (s.m[a] ^ v) >> b & 1:
                if v >> b & 1: s.rise[j] = s.t
                else: s.pulses.append((s.rise[j], j, (s.t - s.rise[j]) / 8))
        s.m[a] = v

    def ptr(s, n): return s.r[n] | s.r[n + 1] << 8
    def setptr(s, n, v): s.r[n], s.r[n + 1] = v & 255, v >> 8 & 255
    def push(s, v): s.m[s.sp] = v >> 8; s.m[s.sp - 1] = v & 255; s.sp -= 2
    def pop(s): s.sp += 2; return s.m[s.sp - 1] | s.m[s.sp] << 8

    def sub(s, a, b, c, keep=False):
        x = a - b - c
        s.C, y = int(x < 0), x & 255
        s.Z = int(y == 0 and (s.Z if keep else 1))
        s.N = y >> 7
        s.V = ((a ^ b) & (a ^ y)) >> 7
        return y

    def logic(s, y): s.Z, s.N, s.V = int(y == 0), y >> 7, 0; return y

    def step(s):
        o = W[s.pc]; s.pc += 1; r = s.r; cyc = 1
        d, rr, hd, k = o >> 4 & 31, o & 15 | o >> 5 & 16, 16 + (o >> 4 & 15), o >> 4 & 0xF0 | o & 15
        top = o >> 12
        if top in (0, 1, 2) and o & 0xFF00 != 0x0100:
            f = o >> 10
            if f == 0x03 or f == 0x07:
                x = r[d] + r[rr] + (s.C if f == 7 else 0); y = x & 255
                s.V = (~(r[d] ^ r[rr]) & (r[d] ^ y)) >> 7 & 1; s.C, s.Z, s.N = x >> 8, int(y == 0), y >> 7; r[d] = y
            elif f == 0x06: r[d] = s.sub(r[d], r[rr], 0)
            elif f == 0x02: r[d] = s.sub(r[d], r[rr], s.C, True)
            elif f == 0x05: s.sub(r[d], r[rr], 0)
            elif f == 0x01: s.sub(r[d], r[rr], s.C, True)
            elif f == 0x09: r[d] = s.logic(r[d] ^ r[rr])
            elif f == 0x08: r[d] = s.logic(r[d] & r[rr])
            elif f == 0x0B: r[d] = r[rr]
            else: raise SystemExit(f"FAIL: opcode {o:04X}")
        elif o & 0xFF00 == 0x0100: a, b = (o >> 4 & 15) * 2, (o & 15) * 2; r[a], r[a + 1] = r[b], r[b + 1]
        elif top == 0xE: r[hd] = k
        elif top == 3: s.sub(r[hd], k, 0)
        elif top == 6: r[hd] = s.logic(r[hd] | k)
        elif top == 7: r[hd] = s.logic(r[hd] & k)
        elif o & 0xFE0F == 0x9000: r[d] = s.read(W[s.pc]); s.pc += 1; cyc = 2
        elif o & 0xFE0F == 0x9200: a = W[s.pc]; s.pc += 1; s.write(a, r[d]); cyc = 2
        elif o & 0xFE0F in (0x900D, 0x9009): n = 26 if o & 4 else 28; p = s.ptr(n); r[d] = s.read(p); s.setptr(n, p + 1); cyc = 2
        elif o & 0xFE0E == 0x920C: p = s.ptr(26); s.write(p, r[d]); s.setptr(26, p + (o & 1)); cyc = 2
        elif o & 0xFE0F == 0x9005: p = s.ptr(30); r[d] = ROM[p]; s.setptr(30, p + 1); cyc = 3
        elif o & 0xD000 == 0x8000:
            a = s.ptr(28 if o & 8 else 30) + (o & 7 | o >> 7 & 0x18 | o >> 8 & 0x20); cyc = 2
            if o & 0x200: s.write(a, r[d])
            else: r[d] = s.read(a)
        elif o & 0xFE0F == 0x940A: r[d] = y = r[d] - 1 & 255; s.Z, s.N, s.V = int(y == 0), y >> 7, int(y == 127)
        elif o & 0xFE0F == 0x9403: r[d] = y = r[d] + 1 & 255; s.Z, s.N, s.V = int(y == 0), y >> 7, int(y == 128)
        elif o & 0xFF00 == 0x9600: n = 24 + (o >> 4 & 3) * 2; s.setptr(n, s.ptr(n) + (o & 15 | o >> 2 & 0x30)); cyc = 2
        elif o == 0x9508: s.pc = s.pop(); cyc = 5
        elif o == 0x94F8: pass
        elif o & 0xFD00 == 0x9800:
            a, b = 0x20 + (o >> 3 & 31), 1 << (o & 7)
            s.write(a, s.m[a] | b if o & 0x200 else s.m[a] & ~b); cyc = 2
        elif o & 0xF800 == 0xB800:
            a = 0x20 + (o & 15 | o >> 5 & 0x30)
            if a not in (0x5D, 0x5E): s.write(a, r[d])
        elif top in (0xC, 0xD):
            if top == 0xD: s.push(s.pc); cyc = 4
            else: cyc = 2
            s.pc += (o & 0xFFF) - (o >> 11 & 1) * 4096
        elif o & 0xF800 == 0xF000 or o & 0xF800 == 0xF400:
            bit = o & 7; v = [s.C, s.Z, s.N, s.V, s.N ^ s.V][bit]
            if v == (0 if o & 0x400 else 1): s.pc += (o >> 3 & 127) - (o >> 9 & 1) * 128; cyc = 2
        elif o & 0xFE08 == 0xFE00:
            if r[d] >> (o & 7) & 1: s.pc += 2 if W[s.pc] & 0xFC0F == 0x9000 else 1; cyc = 2
        else: raise SystemExit(f"FAIL: opcode {o:04X}")
        s.t += cyc

    def run(s, ms):
        end = s.t + int(ms * MS)
        while s.t < end: s.step()

    def cur(s): return [s.m[0x200 + 2 * i] | s.m[0x201 + 2 * i] << 8 for i in range(6)]

    def ask(s, power, target, wait=20):
        p = [0xA5, power] + [b for t in target for b in (t & 255, t >> 8)]
        x = 0
        for b in p: x ^= b
        n = len(s.tx); s.host(p + [x]); s.run(wait)
        return [b for _, b in s.tx[n:]]


def parse(b):
    x = 0
    for v in b: x ^= v
    assert len(b) == 15 and b[0] == 0x5A and x == 0, f"bad reply {b}"
    return b[1], [b[2 + 2 * i] | b[3 + 2 * i] << 8 for i in range(6)]


MID = [2944, 2944, 2944, 2944, 2944, 2016]
m = Mcu()
m.run(50)
assert parse(m.ask(3, MID)) == (0x30, MID), "boots with power off and marks its version"
m.ask(2, [4000] * 6)
assert parse(m.ask(3, MID))[0] == 0x30, "full power from off is refused"
assert m.m[0x80] == 0x02, "servo supply stays off"
start = [2500, 2944, 2944, 2944, 2944, 2016]
m.ask(0, start)
assert parse(m.ask(1, start)) == (0x31, start) and m.m[0x80] == 0x22, "soft start begins at the given pose"
assert parse(m.ask(2, start))[0] == 0x32
bad = [0xA5, 2] + [0] * 12 + [1]
n = len(m.tx); m.host(bad); m.run(60); assert len(m.tx) == n, "bad checksum is ignored"

# Far target while the host talks as fast as it can: every frame must stay 20 ms and move at most 64 ticks.
m.pulses.clear()
goal, hist = [9999, 0, 9999, 0, 9999, 9999], []
for _ in range(60): m.ask(2, goal, 10)
f = [t for t, j, _ in m.pulses if j == 0]
gaps = [(b - a) / MS for a, b in zip(f, f[1:])]
w = [x for _, j, x in m.pulses if j == 0]
steps = [b - a for a, b in zip(w, w[1:])]
assert max(gaps) < 20.3 and min(gaps) > 19.7, f"servo frames {min(gaps):.2f}..{max(gaps):.2f} ms"
assert max(steps) < 66 and 62 < sum(steps[3:20]) / 17 < 65, f"steps {steps}"
print(f"servo frame {min(gaps):.2f}..{max(gaps):.2f} ms, {sum(steps[3:20]) / 17 * 50 * 180 / 3712:.1f} deg/s under full traffic")
at = m.cur(); p, now = parse(m.ask(3, MID, 60)); m.run(100)
assert max(abs(a - b) for a, b in zip(now, m.cur())) <= 64 and max(abs(a - b) for a, b in zip(at, m.cur())) <= 64 * 4, "freeze holds"
for _ in range(75): m.ask(2, goal)
assert m.cur() == [HI[0], LO[1], HI[2], LO[3], HI[4], HI[5]], f"limits: {m.cur()}"
for _ in range(75): m.ask(2, [0, 9999, 0, 9999, 0, 0])
assert m.cur() == [LO[0], HI[1], LO[2], HI[3], LO[4], LO[5]], f"limits: {m.cur()}"
assert m.lost == 0, f"{m.lost} received bytes lost"
w = [x for _, j, x in m.pulses if j == 1][-1]
assert abs(w - HI[1]) < 4, f"pulse {w}"
m.ask(0, MID); assert m.m[0x80] == 0x02, "power off"
print("firmware: all checks passed")
