"""現状の wall.step を確認用の画像にする。

out/img/section_x*.png : 断面図（YZ 面）。ケース・PCB・プレート・スイッチ・キーキャップ・2U スタビ
out/img/iso.png        : 斜めから見た図
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import import_step, Plane, Rectangle, Location, Compound

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out/img"
OUT.mkdir(parents=True, exist_ok=True)

asm = import_step(ROOT / "data/step/wall.step")
P = {c.label: c for c in asm.children}
case, pcb, plate, sw, cap = P["SOLID"], P["PCB_v1"], P["TopPlate_v2"], P["MX_Switch_v2"], P["R2_1u_v2"]

# 2U スタビ（KiCad SW24 の位置: wall 座標で x=0, y=-28.57）。原点・高さは STEP 側の定義のまま、
# スイッチと同じ高さ基準（PCB 上面 z=4.6）に置いた仮配置。
stab = Compound(import_step(ROOT / "data/step/stabilizer_2u.step").solids()).moved(Location((0, -28.57, 4.6), (0, 0, 180)))

COLORS = {"case": "#4f8a5b", "pcb": "#2b2b2b", "plate": "#9aa4ad", "switch": "#c9a227",
          "cap": "#d9d4c7", "stab": "#a03a3a"}


def section(shape, x):
    shape = Compound(shape.solids())  # 入れ子の位置を確実に反映させる
    plane = Plane.YZ.offset(x)
    big = plane * Rectangle(1000, 1000)
    try:
        r = shape & big
    except Exception:
        return []
    faces = r.faces() if hasattr(r, "faces") else []
    polys = []
    for f in faces:
        for w in [f.outer_wire()] + list(f.inner_wires()):
            pts = [w.position_at(t / 200) for t in range(201)]
            polys.append([(p.Y, p.Z) for p in pts])
    return polys


def draw_section(x, items, fname, title, xlim=None):
    fig, ax = plt.subplots(figsize=(14, 5))
    for name, shape in items:
        for poly in section(shape, x):
            ax.add_patch(Polygon(poly, closed=True, fc=COLORS[name], ec="black", lw=0.4, alpha=0.85))
    ax.set_aspect("equal")
    ax.autoscale_view()
    if xlim:
        ax.set_xlim(*xlim)
    ax.set_xlabel("Y [mm]  (- 手前 / + 奥)")
    ax.set_ylabel("Z [mm]")
    ax.set_title(title)
    ax.grid(True, lw=0.3)
    handles = [plt.Rectangle((0, 0), 1, 1, fc=COLORS[n]) for n, _ in items]
    ax.legend(handles, [n for n, _ in items], loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / fname, dpi=130)
    plt.close(fig)


plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]

draw_section(-104.78, [("case", case), ("pcb", pcb), ("plate", plate), ("switch", sw), ("cap", cap)],
             "section_x-104.png", "断面 x=-104.8（左端のキー列）")
draw_section(0.0, [("case", case), ("pcb", pcb), ("plate", plate)],
             "section_x0.png", "断面 x=0（中央・背面 USB 予定位置）")
draw_section(11.9, [("case", case), ("pcb", pcb), ("plate", plate), ("stab", stab)],
             "section_x12_stab.png", "断面 x=11.9（2U スタビのネジ位置）")
draw_section(38.1, [("case", case), ("pcb", pcb), ("plate", plate)],
             "section_x38_tab.png", "断面 x=38.1（プレートのネジ留めタブ）")


# 斜めから見た図
def tris(shape, tol=0.3):
    verts, faces = shape.tessellate(tol)
    return [[(verts[i].X, verts[i].Y, verts[i].Z) for i in f] for f in faces]


fig = plt.figure(figsize=(14, 7))
ax = fig.add_subplot(111, projection="3d")
board = [c for c in pcb.children if c.label.startswith("ACUITY47_PCB")][0]
for shape, color, a in [(case, COLORS["case"], 0.35), (plate, COLORS["plate"], 0.9),
                        (board.moved(Location((0, 0, 3.0))), "#1f5f3a", 0.9),
                        (sw, COLORS["switch"], 1), (cap, COLORS["cap"], 1)]:
    ax.add_collection3d(Poly3DCollection(tris(shape), fc=color, ec="none", alpha=a))
ax.set_xlim(-140, 140); ax.set_ylim(-60, 60); ax.set_zlim(-20, 25)
ax.set_box_aspect((280, 120, 45))
ax.view_init(elev=28, azim=-60)
ax.set_axis_off()
fig.tight_layout()
fig.savefig(OUT / "iso.png", dpi=130)
print("saved", sorted(p.name for p in OUT.iterdir()))
