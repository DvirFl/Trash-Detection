"""Full cost of the cart and of each drive, in $. Run: python costs.py. Items marked * are guesses."""
ILS, VAT = 3.3, 1.18                      # shekels per dollar (rounded); VAT on imports and their shipping

CART = {"plywood sheet 17 mm": 188.8 / ILS, "cutting *": 80 / ILS, "2 wheels 200 x 50": 141.4 / ILS, "caster with brake": 106.1 / ILS,
        "bolts, screws, glue *": 120 / ILS, "handle, mast wood *": 50 / ILS, "paint *": 50 / ILS}
SAFE = {"wireless stop with power relay *": 100, "12 V converter *": 25}
BATTERY = {"24 V 20 Ah LiFePO4": 1395 / ILS}
DRIVES = {
    "A hub servo motors": {"motors, driver, shipping * (landed)": (2 * 115 + 158 + 150) * VAT, "adapter, wiring, plates *": 60} | BATTERY | SAFE,
    "B hoverboard": {"new hoverboard with battery": 799 / ILS, "2 encoders with wheel *": 60, "programmer, small controller *": 20,
                     "axle clamps, wiring *": 40} | SAFE,
    "B, if its board can't be used": {"as B": 799 / ILS + 120 + 125, "other controller, landed *": 180},
    "C geared motors": {"2 motors 250 W": 998 / ILS, "RoboClaw 2x15A, shipping * (landed)": (99.95 + 40) * VAT, "2 encoders *": 60,
                        "wheel hubs, wiring *": 90} | BATTERY | SAFE,
}

if __name__ == "__main__":
    cart = sum(CART.values())
    print(f"cart: ${cart:.0f} (ILS {cart * ILS:.0f})")
    for k, v in DRIVES.items():
        print(f"{k}: ${sum(v.values()):.0f}, with cart ${sum(v.values()) + cart:.0f}")
