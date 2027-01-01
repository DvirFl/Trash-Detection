"""Collection rate against litter density and number of arms."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from rover_arms.throughput import rate  # noqa: E402

for density in (1, 5, 20, 60):
    print(f"{density} butts per m2")
    for arms in (1, 2, 4):
        r = rate(arms, density)
        print(f"  {arms} arms: {r.per_minute:4.1f} butts/min, {100 * r.speed:4.1f} cm/s, strip {r.width:.2f} m, "
              f"{100 * r.share:3.0f}% of the 0.9 m strip")
