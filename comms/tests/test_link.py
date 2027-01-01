import multiprocessing as mp
import socket
import time

from rover_comms.links import UdpLink
from rover_comms.mission import Mission
from rover_comms.node import Node
from rover_comms.runner import Comms
from rover_comms.security import new_keys

M = Mission((31.25, 34.79), (60, 40), (1, 2, 3))


def rover(me, keys, port, out):
    c = Comms(Node(me, 1, M, keys), UdpLink(port, "127.255.255.255")).start(50)
    time.sleep(1)
    with c.lock:
        c.node.claim(7, time.monotonic())
    time.sleep(6)
    with c.lock:
        out.put((me, c.node.holder(7, time.monotonic()), sorted(c.node.peers)))
    c.close()


def test_three_processes_over_udp():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("", 0))
        port = s.getsockname()[1]
    ctx, keys = mp.get_context("spawn"), new_keys()
    out = ctx.Queue()
    ps = [ctx.Process(target=rover, args=(i, keys, port, out)) for i in (1, 2, 3)]
    [p.start() for p in ps]
    got = {m: (h, p) for m, h, p in (out.get(timeout=40) for _ in ps)}
    [p.join() for p in ps]
    assert len({h for h, _ in got.values()}) == 1
    assert all(p == [i for i in (1, 2, 3) if i != m] for m, (_, p) in got.items())
