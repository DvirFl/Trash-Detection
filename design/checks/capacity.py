"""How the container and emptying limit net collection rate. First-order check, not physics."""
from __future__ import annotations

from dataclasses import dataclass
from math import pi

PACKING = 0.55          # assumed share of the container that loose, uncrushed items fill


def cylinder(length: float, dia: float) -> float:
    return 1e3 * length * pi * dia ** 2 / 4


# Litres per item, mean sizes of sim/garbage_sim/litter.py
LARGE = {"can": cylinder(.115, .0555), "cup": cylinder(.09, .06), "bottle": cylinder(.20, .064),
         "carton": 1e3 * .105 * .06 * .04, "bag": 1e3 * .11 * .075 * .0375}


@dataclass(frozen=True)
class Container:
    litres: float
    empty_s: float      # drive to the drop point, unload, drive back

    def items(self, large_share: float) -> float:
        per_item = large_share * sum(LARGE.values()) / len(LARGE)
        return self.litres * PACKING / per_item

    def net_rate(self, gross: float, large_share: float = .5) -> float:
        """Items per minute including emptying, from the gross rate per minute."""
        n = self.items(large_share)
        return n / (n / gross + self.empty_s / 60)


if __name__ == "__main__":
    two, gain = 8.0, 1.4
    print("litres  items  min to fill  net(two)  net(four)  gain left of 1.40")
    for litres in (8.6, 20, 30, 40, 60):
        c = Container(litres, 180)
        a, b = c.net_rate(two), c.net_rate(two * gain)
        print(f"{litres:6} {c.items(.5):6.0f} {c.items(.5) / two:12.1f} {a:9.1f} {b:10.1f} {b / a:10.2f}")
