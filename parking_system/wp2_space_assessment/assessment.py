import numpy as np

from ..common.geometry import to_world
from .bay import Decision
from .clearance import clearances


def needed_width(vehicle, cfg):
    return 2*vehicle.half_width + 2*cfg["side_margin_m"]


def front_room(grid, bay, vehicle, reach):
    """Free distance from the bay mouth straight out across the aisle, over the robot's width.

    Returns reach when nothing is hit within it.
    """
    offsets = np.linspace(-vehicle.half_width, vehicle.half_width, 9)
    starts = to_world(bay.mouth, np.column_stack((offsets, np.zeros_like(offsets))))
    hits = [grid.ray(s, bay.goal[2], reach) for s in starts]
    return min((h for h in hits if h is not None), default=reach)


def assess(grid, bay, vehicle, cfg):
    """Decide whether a detected bay is usable, from the map alone.

    Sets bay.decision to ACCEPT, a REJECT_ reason, or PENDING_UNOBSERVED when too little of the
    footprint has been seen; bay.detail holds the measurements. Whether a reverse path
    into the bay exists is decided afterwards by manoeuvre planning.
    """
    if bay.goal is None:
        return bay.decision
    m = cfg["side_margin_m"]
    body = grid.rectangle(bay.goal, -vehicle.rear - m, vehicle.front,
                          -vehicle.half_width - m, vehicle.half_width + m)
    occupied, free = grid.summary(body)
    room = front_room(grid, bay, vehicle, cfg["clearance_range_m"] + cfg["min_front_room_m"])
    bay.detail.update(occupied_points=occupied, free_fraction=round(free, 3), width_m=round(bay.width, 2),
                      needed_width_m=round(needed_width(vehicle, cfg), 2), front_room_m=round(room, 2),
                      **clearances(grid, bay.goal, vehicle, cfg))
    if bay.width < needed_width(vehicle, cfg):
        bay.decision = Decision.REJECT_TOO_NARROW
    elif occupied:
        bay.decision = Decision.REJECT_FINAL_POSE
    elif free < cfg["min_free_fraction"]:
        bay.decision = Decision.PENDING_UNOBSERVED
    elif room < cfg["min_front_room_m"]:
        bay.decision = Decision.REJECT_NO_TURNING_ROOM
    else:
        bay.decision = Decision.ACCEPT
    return bay.decision
