"""wall.step をコピーして、ケース本体の傾斜を 0°（底面が PCB と平行）にする。

やること:
  - data/step/wall.step を読み込む（元のファイルは上書きしない）
  - ケース本体（SOLID）の底を z = BOTTOM_Z で水平に切りそろえる
    （今の底は手前 z=-2.0 → 奥 z=-16.39 の 7° の斜面。手前の高さを残して奥側を削る）
  - PCB は data/step/ACUITY47.step（KiCad から書き出し、厚み 1.6mm とソケットを直したもの）に入れ替える
    （wall.step の PCB_v1 は穴の位置が実際の基板と 2.05mm ずれているため。ANALYSIS.md 13・14 章）
  - プレートは位置を変えずにそのまま入れる
  - スイッチ 47 個・キーキャップ 47 個（PANTONE 908 C 近似の色）・2U スタビを、実際の基板の位置に並べる
    （置き方は src/keyboard_parts.py。wall.step にあった 1 個ずつのスイッチ・キーキャップは使わない）

出力:
  out/wall_flat.step              … Fusion で確認する用（アセンブリ、単位 mm）
  out/img/flat_section_x*.png     … 断面図
  out/img/flat_iso.png            … 斜めから見た図

実行: cd case && uv run python src/flat_case.py
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import Box, Compound, Location, Plane, Pos, Rectangle, export_step, import_step

import keyboard_parts as kp

# ============================================================================
# パラメータ（単位 mm）
# ============================================================================
BOTTOM_Z = -2.0           # 平らにした底面の z（今の手前の下の角と同じ高さ）
DENSITY_AL = 2.70e-3      # A6061 [g/mm³]
PCB_STEP = "data/step/ACUITY47.step"   # 基板の下面が z=0 の STEP
PCB_BOTTOM_Z = 3.0        # ケースの中での基板の下面の高さ（今のまま）
SECTIONS_X = [-104.78, 0.0, 11.9, 38.1]   # 断面図を描く位置（左端の列 / 中央 / 2U スタビ / タブ）
# ============================================================================

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out"
IMG = OUT / "img"
IMG.mkdir(parents=True, exist_ok=True)

asm = import_step(ROOT / "data/step/wall.step")
P = {c.label: c for c in asm.children}
case_old = Compound(P["SOLID"].solids())

# PCB を入れ替える
pcb_new = import_step(ROOT / PCB_STEP)
pcb_new.label = "PCB"
pcb_new.location = Location((0, 0, PCB_BOTTOM_Z))
P["PCB"] = pcb_new

# スイッチ・キーキャップ・スタビ
switches = kp.build_switches()
keycaps = [c[-1] for c in kp.build_keycaps()]
stab = kp.build_stabilizer()
P["Switches"] = Compound(label="Switches", children=switches)
P["Keycaps"] = Compound(label="Keycaps", children=keycaps)
P["Stabilizer_2U"] = stab
print(f"スイッチ {len(switches)} 個、キーキャップ {len(keycaps)} 個（色 #{kp.KEYCAP_COLOR_HEX:06X}）、2U スタビ 1 個")

# 底を水平に切る（z >= BOTTOM_Z の部分だけ残す）
keep = Pos(0, 0, BOTTOM_Z + 100) * Box(1000, 1000, 200)
case_flat = case_old & keep
case_flat.label = "SOLID"

# --- 確認用の数値 ---
bo, bf = case_old.bounding_box(), case_flat.bounding_box()
print(f"今のケース  : z {bo.min.Z:.2f}〜{bo.max.Z:.2f}, 体積 {case_old.volume/1000:.0f} cm³ "
      f"→ {case_old.volume*DENSITY_AL:.0f} g")
print(f"平らなケース: x ±{bf.max.X:.2f}, y ±{bf.max.Y:.2f}, z {bf.min.Z:.2f}〜{bf.max.Z:.2f}"
      f"（高さ {bf.size.Z:.2f}）, 体積 {case_flat.volume/1000:.0f} cm³ → {case_flat.volume*DENSITY_AL:.0f} g")
print(f"床（z=0）の下の厚み: {0 - BOTTOM_Z:.2f} mm（どこでも同じ）")

# 他の部品と重なっていないか（切っただけなので増えないはずだが、念のため）
for name in ["PCB", "TopPlate_v2", "Switches", "Keycaps", "Stabilizer_2U"]:
    part = Compound(P[name].solids())
    v_old = (case_old & part).volume
    v_new = (case_flat & part).volume
    print(f"  ケース × {name:13s}: 重なり 今 {v_old:7.1f} mm³ / 平ら {v_new:7.1f} mm³")

# --- STEP に書き出す ---
parts = [P["PCB"], P["TopPlate_v2"], P["Switches"], P["Keycaps"], P["Stabilizer_2U"], case_flat]
assy = Compound(label="wall_flat", children=parts)
export_step(assy, OUT / "wall_flat.step")
print("saved:", OUT / "wall_flat.step")

# --- 画像 ---
plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
COL = {"case": "#4f8a5b", "pcb": "#2b2b2b", "plate": "#9aa4ad", "switch": "#c9a227",
       "cap": f"#{kp.KEYCAP_COLOR_HEX:06X}", "stab": "#a03a3a"}
pcb, plate, sw, cap = (Compound(P[n].solids()) for n in ["PCB", "TopPlate_v2", "Switches", "Keycaps"])


def section(shape, x):
    try:
        r = shape & (Plane.YZ.offset(x) * Rectangle(1000, 1000))
    except Exception:
        return []
    polys = []
    for f in r.faces():
        for w in [f.outer_wire()] + list(f.inner_wires()):
            polys.append([(q.Y, q.Z) for q in (w.position_at(t / 200) for t in range(201))])
    return polys


for x in SECTIONS_X:
    fig, ax = plt.subplots(figsize=(14, 4.5))
    for name, s in [("case", case_flat), ("pcb", pcb), ("plate", plate), ("switch", sw), ("cap", cap),
                    ("stab", Compound(stab.solids()))]:
        for poly in section(s, x):
            ax.add_patch(Polygon(poly, closed=True, fc=COL[name], ec="black", lw=0.4, alpha=0.85))
    ax.plot([-58.6, 58.6], [-2.0, bo.min.Z], "--", color="gray", lw=0.8, label="今の底面（7°）")
    ax.set_aspect("equal"); ax.set_xlim(-62, 62); ax.set_ylim(-18, 25)
    ax.grid(True, lw=0.3)
    ax.set_xlabel("Y [mm]  (- 手前 / + 奥)"); ax.set_ylabel("Z [mm]")
    ax.set_title(f"傾斜 0° — 断面 x={x:.1f}（底面 z={BOTTOM_Z}、高さ {bf.size.Z:.1f}mm）")
    handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in COL]
    h2, l2 = ax.get_legend_handles_labels()
    ax.legend(handles + h2, ["ケース", "PCB", "プレート", "スイッチ", "キーキャップ", "スタビ"] + l2, loc="lower left", fontsize=8)
    fig.tight_layout()
    fig.savefig(IMG / f"flat_section_x{x:.0f}.png", dpi=130)
    plt.close(fig)


def tris(shape, tol=0.3):
    out = []
    for fc in shape.faces():
        try:
            v, f = fc.tessellate(tol)
        except AttributeError:
            continue
        out += [[(v[i].X, v[i].Y, v[i].Z) for i in t] for t in f]
    return out


fig = plt.figure(figsize=(14, 7))
ax = fig.add_subplot(111, projection="3d", proj_type="ortho")
board = [c for c in P["PCB"].children if c.label.startswith("ACUITY47_PCB")][0]
for shape, color, a in [(case_flat, COL["case"], 0.35), (plate, COL["plate"], 0.9),
                        (Compound(board.solids()).moved(Location((0, 0, PCB_BOTTOM_Z))), "#1f5f3a", 0.9),
                        (cap, COL["cap"], 1)]:
    ax.add_collection3d(Poly3DCollection(tris(shape), fc=color, ec="none", alpha=a))
ax.set_xlim(-140, 140); ax.set_ylim(-60, 60); ax.set_zlim(-5, 25)
ax.set_box_aspect((280, 120, 30))
ax.view_init(elev=22, azim=-60)
ax.set_axis_off()
ax.set_title(f"傾斜 0°（高さ {bf.size.Z:.1f}mm）")
fig.tight_layout()
fig.savefig(IMG / "flat_iso.png", dpi=130)
plt.close(fig)
print("saved:", sorted(p.name for p in IMG.glob("flat_*.png")))
