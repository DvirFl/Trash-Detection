"""Actuator data at 12 V. Torques in N*m, speeds in rad/s, masses in kg."""
from dataclasses import dataclass

KGCM = 0.0980665


@dataclass(frozen=True)
class Servo:
    name: str
    stall: float      # stall torque
    rated: float      # continuous design limit
    speed: float      # no-load speed
    mass: float
    stall_amps: float
    count: int = 1    # servos sharing one joint

    def paired(self) -> "Servo":
        return Servo(f"2x {self.name}", 2 * self.stall, 2 * self.rated, self.speed,
                     2 * self.mass, 2 * self.stall_amps, 2 * self.count)


# Waveshare docs: 30 kg.cm stall, 10 kg.cm rated, 45 rpm, 2.7 A. Mass is from memory.
STS3215 = Servo("STS3215", 30 * KGCM, 10 * KGCM, 4.71, 0.055, 2.7)
# Seller's sheet (aifitlab.com): 50 kg.cm stall, 16 kg.cm rated, 4.2 A stall, 74.5 g. Speed from Welectron: 0.133 s/60deg.
STS3250 = Servo("STS3250", 50 * KGCM, 16 * KGCM, 7.87, 0.0745, 4.2)
