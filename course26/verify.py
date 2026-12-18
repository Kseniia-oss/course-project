from .motion import targets
from .world import maze_boxes, distance
from pathlib import Path
import json, sys


def verify(path):
    c = json.loads(Path("config/r12.json").read_text())
    boxes = maze_boxes(path)
    reference = json.loads(Path("config/geometry.json").read_text())
    if sorted(boxes) != sorted(reference):
        raise ValueError("Unexpected maze geometry. Check world file before use.")
    for i, p in enumerate([c["spawn"]] + targets(c["spawn"], c["offsets"])):
        d = min(distance(p, b) for b in boxes + [c["box"]])
        print("P%d (%.2f, %.2f) clearance %.3f m" % (i, *p, d))
        if d < c["clearance"] + 1.4143 * c["resolution"]:
            raise ValueError("Blocked waypoint")
    if min(distance(c["box"][:2], b) for b in boxes) <= max(c["box"][2:]) / 2:
        raise ValueError("Box overlaps a wall")


if __name__ == "__main__":
    verify(sys.argv[1])
