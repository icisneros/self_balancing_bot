// A is bit 0, B is bit 1. Positive when A leads B.
static inline void decode(volatile unsigned *wheel, unsigned ab) {
    unsigned prev = wheel[0], change = prev ^ ab;
    if (!change) return;
    wheel[0] = ab;
    if (change == 3) {
        wheel[3]++;
        return;
    }
    wheel[1] += ((prev >> 1) ^ ab) & 1 ? 1u : -1u;
    wheel[2]++;
}
