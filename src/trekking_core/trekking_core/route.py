from enum import Enum


class Route(str, Enum):
    """Instrução de uma placa de trânsito. O valor é o texto usado em JSON e logs."""
    RIGHT = "right"
    LEFT = "left"
    STRAIGHT = "straight"
    NO_RIGHT = "no_right"
    NO_LEFT = "no_left"
    NO_STRAIGHT = "no_straight"
