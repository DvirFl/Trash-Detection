"""Needle lock on a Raspberry Pi Pico, in MicroPython. Copy this file and lock.py to the board. NEVER RUN ON A BOARD YET.

Foot sensor (49E) on GP26, needle servo on UART0: GP0 and GP1 through the circuit that joins them to the one-wire bus, which is not
drawn yet. Main computer on USB: it sends "out", "in" or "alive" at least every 0.5 s, and gets a line of state back every 0.1 s.
"""
import sys
import time

import select
from machine import ADC, UART, WDT, Pin

from lock import Lock, travel

TABLE = None                   # [(volts, mm), ...] sorted by volts, measured at 0, 2, 7 and 14 mm. The needles stay in without it
SERVO, GOAL_IN, GOAL_OUT = 9, None, None       # servo id, and its positions with the needles in and out. To be measured

if TABLE is None or GOAL_IN is None or GOAL_OUT is None:
    raise SystemExit("measure TABLE, GOAL_IN and GOAL_OUT first")

foot, bus, usb, dog = ADC(26), UART(0, 1000000, tx=Pin(0), rx=Pin(1)), select.poll(), WDT(timeout=1000)
usb.register(sys.stdin, select.POLLIN)


def write(register, *data):
    core = bytes([SERVO, len(data) + 3, 3, register]) + bytes(data)
    bus.write(b"\xff\xff" + core + bytes([~sum(core) & 0xFF]))


def goal(position):
    write(42, position & 0xFF, position >> 8)


lock, text, sent = Lock(time.ticks_ms()), "", 0
goal(GOAL_IN)
write(40, 1)                                   # torque on
clock, last = 0, time.ticks_ms()               # ticks_ms wraps round, so count the time here
lock.heard = 0
while True:
    t = time.ticks_ms()
    clock, last = clock + time.ticks_diff(t, last), t
    word = None
    while usb.poll(0):
        c = sys.stdin.read(1)
        if c == "\n":
            word, text = text.strip(), ""
            if word == "in":
                break                          # never let a later word hide this one
        else:
            text = (text + c)[-16:]
    volts = sum(foot.read_u16() for _ in range(8)) / 8 * 3.3 / 65535
    mm = travel(volts, TABLE)
    goal(GOAL_OUT if lock.step(clock, mm, word) else GOAL_IN)
    if clock - sent >= 100:
        sent = clock
        print("out" if lock.out else "in", -1 if mm is None else round(mm, 1), lock.why)
    dog.feed()                                 # if this program hangs, the board restarts and pulls the needles in
    time.sleep_ms(5)
