from dataclasses import dataclass, field
import math


@dataclass
class Bay:
    """A candidate parking bay.

    mouth: (x, y, yaw) of the bay entrance, yaw along the aisle.
    side: +1 if the bay is left of the aisle direction, -1 if right.
    goal: target rear-axle pose (x, y, yaw) when parked.
    decision: "pending", "accept", or a reject reason.
    detail: measurements behind the decision.
    """
    mouth: tuple
    side: int
    goal: tuple
    decision: str = "pending"
    detail: dict = field(default_factory=dict)
    width: float = math.nan
    depth: float = math.nan
    id: int = 0
