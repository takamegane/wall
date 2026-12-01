"""ケース本体（SOLID）の形を調べる: 平面の向き・傾斜、縦方向の材料区間（断面）。"""
import math
from collections import defaultdict
from pathlib import Path

from build123d import import_step, Axis, GeomType

ROOT = Path(__file__).resolve().parents[2]
asm = import_step(ROOT / "data/step/wall.step")
parts = {c.label: c for c in asm.children}
case = parts["SOLID"]
s = case.solids()[0]
print(f"case volume={s.volume/1000:.1f} cm3  mass(A6061 2.70g/cm3)={s.volume/1000*2.70:.0f} g")

print("\nplanar faces grouped by normal (area >= 20 mm2):")
groups = defaultdict(list)
for f in case.faces():
    if f.geom_type != GeomType.PLANE:
        continue
    n = f.normal_at()
    groups[(round(n.X, 3), round(n.Y, 3), round(n.Z, 3))].append(f)
for key, fs in sorted(groups.items(), key=lambda kv: -sum(f.area for f in kv[1])):
    for f in fs:
        if f.area < 20:
            continue
        b = f.bounding_box()
        print(f"  n={key} area={f.area:7.0f} x=[{b.min.X:7.2f},{b.max.X:7.2f}] "
              f"y=[{b.min.Y:7.2f},{b.max.Y:7.2f}] z=[{b.min.Z:6.2f},{b.max.Z:6.2f}]")

print(f"\nnon-planar faces: {sum(1 for f in case.faces() if f.geom_type != GeomType.PLANE)}")
holes = [f for f in case.faces() if f.geom_type == GeomType.CYLINDER]
print("cylinder faces (holes / fillets):")
for f in holes:
    b = f.bounding_box()
    print(f"  r~{f.radius if hasattr(f,'radius') else '?'} center=({f.center().X:.2f},{f.center().Y:.2f}) "
          f"z=[{b.min.Z:.2f},{b.max.Z:.2f}] size=({b.size.X:.2f},{b.size.Y:.2f})")


def z_intervals(x, y):
    pts = case.find_intersection_points(Axis((x, y, -100), (0, 0, 1)))
    zs = sorted({round(p[0].Z if isinstance(p, tuple) else p.Z, 3) for p in pts})
    return zs


print("\nvertical ray hits (z values where the ray crosses the surface):")
for x in (0, -60, -110, 60):
    print(f" x={x}")
    for y in (-58, -55, -50, -45, -40, -30, 0, 30, 40, 45, 50, 55, 58):
        print(f"   y={y:4}: {z_intervals(x, y)}")
