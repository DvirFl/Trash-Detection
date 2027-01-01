"""TACO category names -> the types that matter for choosing a gripper."""
from .types import BUTT

GROUPS = {
    BUTT: ("Cigarette",),
    "bottle_cap": ("Plastic bottle cap", "Metal bottle cap", "Pop tab"),
    "can": ("Drink can", "Food Can", "Aerosol"),
    "bottle": ("Clear plastic bottle", "Other plastic bottle", "Glass bottle", "Glass jar"),
    "cup": ("Paper cup", "Disposable plastic cup", "Foam cup", "Glass cup", "Other plastic cup"),
    "wrapper": ("Plastic film", "Other plastic wrapper", "Crisp packet", "Aluminium foil", "Tissues", "Wrapping paper",
                "Normal paper", "Magazine paper", "Plastified paper bag", "Paper bag", "Polypropylene bag",
                "Aluminium blister pack", "Carded blister pack", "Six pack rings"),
    "stick": ("Plastic straw", "Paper straw", "Plastic utensils"),
    "carton": ("Other carton", "Egg carton", "Drink carton", "Corrugated carton", "Meal carton", "Pizza box",
               "Disposable food container", "Foam food container", "Other plastic container", "Spread tub",
               "Tupperware", "Toilet tube"),
    "bag": ("Single-use carrier bag", "Garbage bag"),
    "glass_shard": ("Broken glass",),
}
TYPE_OF = {name: label for label, names in GROUPS.items() for name in names}


def type_of(taco_name: str) -> str:
    return TYPE_OF.get(taco_name, "other")
