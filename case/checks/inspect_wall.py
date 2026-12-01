"""wall.step の構成と各部品のバウンディングボックスを調べる。"""
from pathlib import Path
from build123d import import_step

ROOT = Path(__file__).resolve().parents[2]
STEP = ROOT / "data/step/wall.step"


def bb(shape):
    b = shape.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z), (b.max.X, b.max.Y, b.max.Z), (b.size.X, b.size.Y, b.size.Z)


def walk(node, depth=0, maxdepth=1):
    label = getattr(node, "label", "") or type(node).__name__
    try:
        mn, mx, sz = bb(node)
        print("  " * depth + f"{label}: size=({sz[0]:.2f}, {sz[1]:.2f}, {sz[2]:.2f}) "
              f"min=({mn[0]:.2f}, {mn[1]:.2f}, {mn[2]:.2f}) max=({mx[0]:.2f}, {mx[1]:.2f}, {mx[2]:.2f})")
    except Exception as e:  # noqa
        print("  " * depth + f"{label}: (bbox error {e})")
    if depth < maxdepth:
        for c in getattr(node, "children", []) or []:
            walk(c, depth + 1, maxdepth)


if __name__ == "__main__":
    asm = import_step(STEP)
    walk(asm, 0, 1)
