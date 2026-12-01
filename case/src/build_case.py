"""ケース（トップ / ボトム）を作る。分割は案1 をもとにした形（ANALYSIS.md 17・18 章）。

決まっていること（オーナーの指示）:
  - 傾斜 0°。ケースの外形・ポケットは out/wall_flat.step の SOLID をそのまま使う
  - トップマウント。プレートのタブ 8 か所を下から M2 でトップに留める
  - プレートを留めるネジの頭は、トップの中に収める（ボトムには頭の逃げを掘らない）
      → 合わせ目を「プレートの下面 − ネジの頭の高さ − 隙間」まで下げる
  - プレートとトップの間に 0.5mm のナイロンワッシャーを挟む（プレートの高さは変えない）
      → トップのプレートの受けを 0.5mm 深くする
  - トップとボトムの留めネジは 8 本（ボトムの底から差して、トップのタップに留める）

まだ入れていないもの: ドーターボード・USB の穴・ウェイト・ゴム足・角の R（JLCCNC のルールに合わせる）

出力:
  out/wall_case.step            … ケース + PCB + プレート + スイッチ + キーキャップ + スタビ + ネジ・ワッシャー
  out/img/case_section.png      … 断面図（全体 / タブのネジ / 留めネジ）
  out/img/case_parts.png        … トップ（下から）とボトム（上から）

実行: cd case && uv run python src/build_case.py
"""
from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (Box, Color, Compound, Cylinder, GeomType, Location, Plane, Pos, Rectangle,
                       export_step, extrude, import_step, make_face, offset)

import keyboard_parts as kp

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out"
IMG = OUT / "img"

# ============================================================================
# パラメータ（単位 mm）
# ============================================================================
BASE_STEP = OUT / "wall_flat.step"      # 傾斜 0° の版（ケースの外形・PCB・プレート）
CASE_BOTTOM_Z, CASE_TOP_Z = -2.0, 15.73
PLATE_Z = (8.1, 9.6)                    # プレートの下面・上面（スイッチで決まるので動かさない）
PLATE_CLEAR = 0.2                       # プレートの外形とトップの受けの隙間（片側）
TAB_HOLES = [(sx * x, sy * 41.1) for x in (38.1, 95.25) for sx in (-1, 1) for sy in (-1, 1)]

# ナイロンワッシャー（プレートとトップの間）。オーナー確認済み（2026-12-02）
WASHER_T, WASHER_OD, WASHER_ID = 0.5, 5.0, 2.2

# ネジはウィルコの M2 なべ小ねじ か トラス小ねじ（オーナー指定、2026-12-02）。長さは 3/4/5/6/8/10/12
#   なべ（U-0000）: 頭径 3.5 / 頭高 1.3、トラス（UT-0000）: 頭径 4.5 / 頭高 1.2
#   どちらでも収まるように、大きい方の値（頭径 4.5、頭高 1.3）で形を決める
HEAD_D, HEAD_H = 4.5, 1.3
# プレートを留めるネジ: M2×5（プレート 1.5 + ワッシャー 0.5 + ねじ込み 3.0）
PS_LEN, PS_HEAD_D, PS_HEAD_H = 5.0, HEAD_D, HEAD_H
HEAD_CLEAR = 0.4                        # ネジの頭の下とボトムの上面の隙間

# トップとボトムの留めネジ 8 本: M2×10（なべ / トラス）
JOIN_SCREWS = [(sx * x, sy * 48.6) for x in (124.8, 66.7) for sx in (-1, 1) for sy in (-1, 1)]
JS_LEN, JS_HEAD_D, JS_HEAD_H = 10.0, HEAD_D, HEAD_H
JS_ENGAGE = 4.0                         # トップにねじ込む長さ（2D）
CBORE_D = HEAD_D + 0.5                  # ボトムの座ぐりの直径（頭の周りに片側 0.25）

M2_TAP_DRILL, M2_CLEAR = 1.6, 2.4
DRILL_EXTRA = 1.0                       # タップの下穴を、ねじ込む長さより深くする量

CASE_COLOR = 0x3F7D4F                   # 表示用（緑のアルマイトのイメージ）
DENSITY_AL = 2.70e-3
# ============================================================================

RECESS_TOP_Z = PLATE_Z[1] + WASHER_T                       # 受けの天井（ワッシャーが当たる面）
SPLIT_Z = round(PLATE_Z[0] - PS_HEAD_H - HEAD_CLEAR, 3)    # 合わせ目
PS_ENGAGE = PS_LEN - (PLATE_Z[1] - PLATE_Z[0]) - WASHER_T   # プレートを留めるネジのねじ込み長さ
JS_TOP_Z = SPLIT_Z + JS_ENGAGE                             # 留めネジの先端
CBORE_DEPTH = (SPLIT_Z - CASE_BOTTOM_Z) - (JS_LEN - JS_ENGAGE)  # 座ぐりの深さ（残りでネジを受ける）


def cyl(x, y, z0, z1, d):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def hexcolor(h):
    return Color(((h >> 16) & 255) / 255, ((h >> 8) & 255) / 255, (h & 255) / 255)


base = import_step(BASE_STEP)
B = {c.label: c for c in base.children}
case0 = Compound(B["SOLID"].solids())
plate_node = B["TopPlate_v2"]
plate = Compound(plate_node.solids())
pcb_node = B["PCB"]


def plate_outline():
    top = max((f for f in plate.faces() if f.geom_type == GeomType.PLANE),
              key=lambda f: (round(f.center().Z, 2), f.area))
    return make_face(top.outer_wire())


def build():
    body = case0
    # プレートの通り道と受け: 合わせ目から受けの天井まで、プレートの外形 + 隙間
    outline = offset(plate_outline(), amount=PLATE_CLEAR)
    outline = outline.moved(Location((0, 0, SPLIT_Z - outline.center().Z)))
    body -= extrude(outline, amount=RECESS_TOP_Z - SPLIT_Z)
    # プレートを留めるネジのタップ（下穴）
    for x, y in TAB_HOLES:
        body -= cyl(x, y, RECESS_TOP_Z, RECESS_TOP_Z + PS_ENGAGE + DRILL_EXTRA, M2_TAP_DRILL)
    # 留めネジ: トップにタップ、ボトムにバカ穴と座ぐり
    for x, y in JOIN_SCREWS:
        body -= cyl(x, y, SPLIT_Z, JS_TOP_Z + DRILL_EXTRA, M2_TAP_DRILL)
        body -= cyl(x, y, CASE_BOTTOM_Z, SPLIT_Z, M2_CLEAR)
        body -= cyl(x, y, CASE_BOTTOM_Z, CASE_BOTTOM_Z + CBORE_DEPTH, CBORE_D)
    top = body & Pos(0, 0, SPLIT_Z + 50) * Box(400, 200, 100)
    bottom = body & Pos(0, 0, SPLIT_Z - 50) * Box(400, 200, 100)
    top.label, bottom.label = "Top", "Bottom"
    top.color = bottom.color = hexcolor(CASE_COLOR)
    return top, bottom


def hardware():
    """ネジとワッシャー（確認用の簡単な形。ネジ山は無し）"""
    # 頭は、なべとトラスの両方を包む円柱（頭径 4.5 × 頭高 1.3）で表す
    ps_head = Compound([cyl(0, 0, -PS_HEAD_H, 0, PS_HEAD_D), cyl(0, 0, 0, PS_LEN, 2.0)])
    js_head = Compound([cyl(0, 0, -JS_HEAD_H, 0, JS_HEAD_D), cyl(0, 0, 0, JS_LEN, 2.0)])
    washer = cyl(0, 0, 0, WASHER_T, WASHER_OD) - cyl(0, 0, -1, WASHER_T + 1, WASHER_ID)
    screws, washers = [], []
    for i, (x, y) in enumerate(TAB_HOLES):
        s = ps_head.moved(Location((x, y, PLATE_Z[0])))
        s.label = f"PlateScrew_M2x{PS_LEN:g}_pan-or-truss_{i + 1}"
        s.color = hexcolor(0x808890)
        screws.append(s)
        w = washer.moved(Location((x, y, PLATE_Z[1])))
        w.label = f"NylonWasher_{i + 1}"
        w.color = hexcolor(0xF2F0E6)
        washers.append(w)
    for i, (x, y) in enumerate(JOIN_SCREWS):
        s = js_head.moved(Location((x, y, CASE_BOTTOM_Z + CBORE_DEPTH)))
        s.label = f"CaseScrew_M2x{JS_LEN:g}_pan-or-truss_{i + 1}"
        s.color = hexcolor(0x808890)
        screws.append(s)
    return screws, washers


def vol(a, b):
    try:
        return (a & b).volume
    except Exception:
        return float("nan")


top, bottom = build()
screws, washers = hardware()
plate_screws = [s for s in screws if s.label.startswith("PlateScrew")]
case_screws = [s for s in screws if s.label.startswith("CaseScrew")]

print(f"合わせ目 z = {SPLIT_Z}（プレートの下面 {PLATE_Z[0]} − ネジの頭 {PS_HEAD_H} − 隙間 {HEAD_CLEAR}）")
print(f"トップ : 高さ {top.bounding_box().size.Z:.2f} mm, {top.volume * DENSITY_AL:.0f} g")
print(f"ボトム : 高さ {bottom.bounding_box().size.Z:.2f} mm, {bottom.volume * DENSITY_AL:.0f} g")
print(f"プレートの受けの天井 z = {RECESS_TOP_Z}（プレートの上面 + ワッシャー {WASHER_T}）")
print(f"プレートを留めるネジ M2×{PS_LEN:g}: ねじ込み {PS_ENGAGE:.1f} mm, 下穴の先端 z={RECESS_TOP_Z + PS_ENGAGE + DRILL_EXTRA:.2f}"
      f"（上面まで残り {CASE_TOP_Z - RECESS_TOP_Z - PS_ENGAGE - DRILL_EXTRA:.2f} mm）")
print(f"留めネジ M2×{JS_LEN:g}: 座ぐり Ø{CBORE_D} × {CBORE_DEPTH:.2f}, ねじ込み {JS_ENGAGE} mm, "
      f"下穴の先端 z={JS_TOP_Z + DRILL_EXTRA:.2f}")
print("確認:")
checks = [
    ("プレート × トップ", vol(plate, top)), ("プレート × ボトム", vol(plate, bottom)),
    ("プレートのネジ × ボトム", sum(vol(s, bottom) for s in plate_screws)),
    ("プレートのネジの頭 × トップ", sum(vol(Compound(s.solids()[:1]), top) for s in plate_screws)),
    ("ワッシャー × トップ", sum(vol(w, top) for w in washers)),
    ("ワッシャー × プレート", sum(vol(w, plate) for w in washers)),
    ("留めネジの頭 × ボトム", sum(vol(Compound(s.solids()[:1]), bottom) for s in case_screws)),
]
for name, v in checks:
    print(f"  {'OK' if v < 0.01 else 'NG'}  {name}: {v:.2f} mm³")
gap_head = SPLIT_Z - (PLATE_Z[0] - PS_HEAD_H)
print(f"  ネジの頭の下とボトムの上面の隙間: {-gap_head:.2f} mm")

# --- STEP ---
switches = kp.build_switches()
keycaps = [c[-1] for c in kp.build_keycaps()]
stab = kp.build_stabilizer()
assy = Compound(label="wall_case", children=[
    top, bottom, pcb_node, plate_node,
    Compound(label="Switches", children=switches),
    Compound(label="Keycaps", children=keycaps),
    stab,
    Compound(label="Hardware", children=screws + washers),
])
export_step(assy, OUT / "wall_case.step")
print("saved:", OUT / "wall_case.step")

# --- 画像 ---
plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
COL = {"top": "#3f7d4f", "bottom": "#8fbf98", "pcb": "#2b2b2b", "plate": "#9aa4ad",
       "switch": "#c9a227", "cap": f"#{kp.KEYCAP_COLOR_HEX:06X}", "screw": "#606870", "washer": "#e8e4d0"}
board = Compound(next(c for c in pcb_node.children if c.label == "ACUITY47_PCB").solids()).moved(pcb_node.location)
sw_c, cap_c = Compound(switches), Compound(keycaps)


def section(shape, x):
    try:
        r = shape & (Plane.YZ.offset(x) * Rectangle(1000, 1000))
    except Exception:
        return []
    polys = []
    for f in r.faces():
        for w in [f.outer_wire()] + list(f.inner_wires()):
            pts = []
            for e in w.order_edges():               # 辺ごとに点を取る（角が丸まらないように）
                n = 1 if e.geom_type == GeomType.LINE else max(4, int(e.length / 0.2))
                pts += [e.position_at(t / n) for t in range(n)]
            polys.append([(q.Y, q.Z) for q in pts])
    return polys


def draw(ax, x, title, xlim, ylim=(-4, 25)):
    items = [("bottom", bottom), ("top", top), ("pcb", board), ("plate", plate), ("switch", sw_c),
             ("cap", cap_c), ("screw", Compound(screws)), ("washer", Compound(washers))]
    for name, s in items:
        for poly in section(s, x):
            ax.add_patch(Polygon(poly, closed=True, fc=COL[name], ec="black", lw=0.35, alpha=0.95))
    ax.axhline(SPLIT_Z, color="purple", ls=":", lw=0.9)
    ax.set_aspect("equal"); ax.set_xlim(*xlim); ax.set_ylim(*ylim)
    ax.grid(True, lw=0.3); ax.set_title(title, fontsize=9)
    ax.set_xlabel("Y [mm]"); ax.set_ylabel("Z [mm]")


fig, axs = plt.subplots(1, 3, figsize=(19, 5), gridspec_kw={"width_ratios": [2.4, 1, 1]})
draw(axs[0], -104.78, f"断面 x=-104.8（全体）  合わせ目 z={SPLIT_Z}（紫の点線）", (-62, 62))
draw(axs[1], 38.1, f"タブ x=38.1（奥）: M2×{PS_LEN:g} + ワッシャー {WASHER_T}mm", (34, 50), (4, 16))
draw(axs[2], 66.7, f"留めネジ x=66.7（奥）: M2×{JS_LEN:g}", (40, 58), (-3, 15))
handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in COL]
fig.legend(handles, ["トップ", "ボトム", "PCB", "プレート", "スイッチ", "キーキャップ", "ネジ", "ワッシャー"],
           loc="lower center", ncol=8, fontsize=9)
fig.tight_layout(rect=(0, 0.06, 1, 1))
fig.savefig(IMG / "case_section.png", dpi=130)
plt.close(fig)


def tris(shape, tol=0.4):
    out = []
    for fc in shape.faces():
        try:
            v, f = fc.tessellate(tol)
        except AttributeError:
            continue
        out += [[(v[i].X, v[i].Y, v[i].Z) for i in t] for t in f]
    return out


def add(ax, shape, color):
    t = tris(shape)
    base_c = np.array(matplotlib.colors.to_rgb(color))
    light = np.array([-0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
    fcs = []
    for tri in t:
        a, b, c = (np.array(v) for v in tri)
        n = np.cross(b - a, c - a); ln = np.linalg.norm(n)
        k = 0.5 + 0.5 * abs(n @ light) / ln if ln > 0 else 0.8
        fcs.append((*np.clip(base_c * k, 0, 1), 1.0))
    ax.add_collection3d(Poly3DCollection(t, facecolors=fcs, edgecolors="none"))


fig = plt.figure(figsize=(18, 7.5))
for i, (shape, title, elev) in enumerate([
        (top, f"トップ（下から見た図、高さ {top.bounding_box().size.Z:.2f}mm）", -38),
        (bottom, f"ボトム（上から見た図、高さ {bottom.bounding_box().size.Z:.2f}mm）: 上面に加工なし", 38)]):
    ax = fig.add_subplot(1, 2, i + 1, projection="3d", proj_type="ortho")
    add(ax, shape, COL["top" if i == 0 else "bottom"])
    ax.view_init(elev=elev, azim=-58)
    ax.set_xlim(-140, 140); ax.set_ylim(-62, 62); ax.set_zlim(-5, 20)
    ax.set_box_aspect((280, 124, 25)); ax.set_axis_off()
    ax.set_title(title, fontsize=11)
fig.tight_layout()
fig.savefig(IMG / "case_parts.png", dpi=120)
plt.close(fig)
print("saved:", IMG / "case_section.png", IMG / "case_parts.png")
