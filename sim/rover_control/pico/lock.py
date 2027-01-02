"""Rules of the needle lock. Plain Python without imports, so that the same file runs on the Pico and in the tests.

The needles may go out only while the foot stands on something, after it has read "up" in the air. They come in when the foot
sensor makes no sense, or when the main computer falls silent.
"""
UP, PRESSED, DEEP = 1.0, 2.0, 12.0       # mm of slide travel
SILENT = 500                             # ms without a word from the main computer
SPARE = 0.15                             # V outside the table that still counts as its end


def travel(volts, table):
    """mm of travel, or None if the reading is outside the table. table: [(volts, mm), ...] sorted by volts."""
    if not table[0][0] - SPARE <= volts <= table[-1][0] + SPARE:
        return None
    for (v0, m0), (v1, m1) in zip(table, table[1:]):
        if volts <= v1:
            return m0 + (m1 - m0) * max(volts - v0, 0) / (v1 - v0)
    return table[-1][1]


class Lock:
    def __init__(self, now):
        self.out, self.seen_up, self.heard, self.why = False, False, now, "start"

    def _in(self, why):
        self.out, self.seen_up, self.why = False, False, why

    def step(self, now, mm, word=None):
        """Call often. mm: travel or None. word: "out", "in", "alive" or None. Returns True if the needles may be out."""
        if word in ("out", "in", "alive"):
            self.heard = now
        if now - self.heard > SILENT:
            self._in("main computer silent")
        elif word == "in":
            self._in("asked")
        elif mm is None:
            self._in("foot sensor broken")
        elif word == "out" and not self.out:
            if not self.seen_up:
                self.why = "refused: foot not seen up before"
            elif not PRESSED <= mm <= DEEP:
                self.why = "refused: foot not pressed"
            else:
                self.out, self.seen_up, self.why = True, False, "out"
        elif not self.out and mm <= UP:
            self.seen_up = True
        return self.out
