import json
import math
import re
import sys

profile, config = sys.argv[1:]
with open(config) as stream:
    cfg = json.load(stream)
smoke = profile == "smoke"
if profile not in ("full", "smoke"):
    raise ValueError("choose full or smoke")


def integer(value, limit):
    if type(value) is not int or not 0 < value <= limit:
        raise ValueError(value)
    return value


def case(engine, scene, shape, width, res, batch, seed):
    heading, gap = cfg["scenes"][scene]
    polygon = cfg["footprints"][shape]
    if not all(re.fullmatch("[a-z][a-z0-9_]*", s) for s in (scene, shape)):
        raise ValueError("invalid scene or shape name")
    if not (math.isfinite(heading) and 0 <= gap <= 100 and 3 <= len(polygon) <= 128):
        raise ValueError("invalid geometry")
    if any(len(p) != 2 or any(not -5 <= x <= 5 for x in p) for p in polygon):
        raise ValueError("invalid vertex")
    area = (
        abs(
            sum(
                x * v - y * u
                for (x, y), (u, v) in zip(polygon, polygon[1:] + polygon[:1])
            )
        )
        / 2
    )
    if not area:
        raise ValueError("zero area")
    print(
        engine,
        scene,
        shape,
        integer(width, 4096),
        integer(batch, 65536),
        2 if smoke else integer(cfg["repeats"], 1000),
        integer(seed, 2147483647),
        res,
        math.radians(heading),
        gap,
        area,
        len(polygon),
        *(x for p in polygon for x in p),
    )


for seed in cfg["seeds"][:1] if smoke else cfg["seeds"]:
    for engine in ["direct", "critic"]:
        batch = 128 if smoke else cfg[engine + "_batch"]
        for scene in cfg["scenes"]:
            for shape in cfg["footprints"]:
                if not smoke or (
                    scene in ("open", "diagonal") and shape in ("compact", "long")
                ):
                    case(engine, scene, shape, 80, 0.05, batch, seed)
        if not smoke:
            case(engine, "diagonal", "long", 160, 0.025, batch, seed)
            for size in cfg["extra_batches"]:
                case(engine, "diagonal", "long", 80, 0.05, size, seed)
            if engine == "direct":
                for width in cfg["scaling_widths"]:
                    case(engine, "diagonal", "long", width, 0.05, batch, seed)
