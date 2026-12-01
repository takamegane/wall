"""PCB の子部品、ドーターボード、スタビ、コネクタの寸法を調べる。"""
from pathlib import Path
from build123d import import_step

ROOT = Path(__file__).resolve().parents[2]
STEP = ROOT / "data/step"


def show(label, shape, ind="  "):
    b = shape.bounding_box()
    print(f"{ind}{label}: size=({b.size.X:.2f},{b.size.Y:.2f},{b.size.Z:.2f}) "
          f"x=[{b.min.X:.2f},{b.max.X:.2f}] y=[{b.min.Y:.2f},{b.max.Y:.2f}] z=[{b.min.Z:.2f},{b.max.Z:.2f}]")


asm = import_step(STEP / "wall.step")
pcb = {c.label: c for c in asm.children}["PCB_v1"]
print("PCB_v1 children (non-repeated or interesting):")
seen = {}
for c in pcb.children:
    name = c.label.split(":")[0]
    seen.setdefault(name, []).append(c)
for name, cs in seen.items():
    if len(cs) <= 3:
        for c in cs:
            show(c.label, c, "  ")
    else:
        zs = [c.bounding_box() for c in cs]
        print(f"  {name} x{len(cs)}: z=[{min(b.min.Z for b in zs):.2f},{max(b.max.Z for b in zs):.2f}]")

for f in ["TheFly_DaughterBoard_V4.2.step", "stabilizer_2u.step", "0781720004.stp",
          "TopPlate.step", "PCB.step", "MX_Switch.step", "R3_1u.step", "R4_1u.step", "Convex_1u.step", "Convex_2u.step"]:
    s = import_step(STEP / f)
    print(f"\n{f}")
    show("total", s)
    for c in (s.children or [])[:12]:
        show(c.label, c, "    ")
