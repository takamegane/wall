"""トップとボトムの分割の 2 案を、比較用の概念モデルにして図にする。

  案1: 分割面 z = 8.1（プレートの下面）  … トップ = 薄い枠、ボトム = 箱
  案2: 分割面 z = 0  （ポケットの床）    … トップ = 深い枠、ボトム = 板

どちらも共通:
  - トップマウント: プレートのタブ（8 か所、Ø2.4）を下から M2 でトップに留める（トップにタップ）
  - トップにプレートの受け（プレートの外形 + 隙間、深さ = プレートの厚み）
  - トップとボトムを留める M2 ネジ 8 本（ボトムの底から差して、トップのタップに留める）
概念モデルなので、角の R・ドーターボード・USB の穴・ウェイト・ゴム足は入れていない。

出力:
  out/split/split{1,2}.step                … Fusion で確認する用
  out/img/split_compare_section.png        … 2 案の断面（タブの位置・留めネジの位置）
  out/img/split{1,2}_parts.png             … トップ（下から）とボトム（上から）の斜めの図

実行: cd case && uv run python src/split_concept.py
"""
from __future__ import annotations

import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (Box, Compound, Cone, Cylinder, GeomType, Location, Plane, Pos, Rectangle,
                       export_step, extrude, import_step, make_face, offset)

import keyboard_parts as kp

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out/split"
IMG = ROOT / "case/out/img"
OUT.mkdir(parents=True, exist_ok=True)

# ============================================================================
# パラメータ（単位 mm）
# ============================================================================
CASE_STEP = ROOT / "case/out/wall_flat.step"   # 傾斜 0° の版（ケース・PCB・プレート）
CASE_TOP_Z, CASE_BOTTOM_Z, FLOOR_Z = 15.73, -2.0, 0.0
PLATE_Z = (8.1, 9.6)
SPLITS = {1: 8.1, 2: 0.0}                      # 案 → 分割面の z

PLATE_CLEAR = 0.2              # プレートの受けとプレートの外形の隙間（片側）
TAB_HOLES = [(sx * x, sy * 41.1) for x in (38.1, 95.25) for sx in (-1, 1) for sy in (-1, 1)]

M2_TAP_DRILL = 1.6             # M2 タップの下穴
M2_CLEAR = 2.4                 # M2 のバカ穴
M2_TAP_DEPTH = 4.0             # タップの深さ（2D）
TAB_HEAD_RELIEF = (5.0, 2.5)   # プレートを留めるネジの頭の逃げ（直径, 深さ）。案1 でボトムに掘る

# トップとボトムの留めネジ 8 本（ベゼルの中央 y=±48.6。四隅と、タブの間 x=±66.7）
JOIN_SCREWS = [(sx * x, sy * 48.6) for x in (124.8, 66.7) for sx in (-1, 1) for sy in (-1, 1)]
CBORE = (4.2, 6.1)             # 案1: ボトムの座ぐり（直径, 深さ）→ 残り 4.0mm を M2×8 で留める
CSINK_D = 4.0                  # 案2: ボトム（板 2mm）の皿もみの直径（90°）

EXPLODE = 22.0                 # 分解図でトップを持ち上げる量
DENSITY_AL = 2.70e-3
# ============================================================================

asm = import_step(CASE_STEP)
P = {c.label: c for c in asm.children}
case = Compound(P["SOLID"].solids())
plate = Compound(P["TopPlate_v2"].solids())
pcb = P["PCB"]
board = Compound(next(c for c in pcb.children if c.label == "ACUITY47_PCB").solids()).moved(pcb.location)


def plate_outline_face():
    """プレートの外形（穴なし）"""
    top = max((f for f in plate.faces() if f.geom_type == GeomType.PLANE), key=lambda f: (round(f.center().Z, 2), f.area))
    return make_face(top.outer_wire())


def cyl(x, y, z0, z1, d):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def build(option: int):
    zs = SPLITS[option]
    body = case
    # プレートの受け（プレートの外形 + 隙間）。案2 はプレートを下から入れるので、床から通す
    outline = offset(plate_outline_face(), amount=PLATE_CLEAR)
    z_from = PLATE_Z[0] if option == 1 else zs
    recess = extrude(outline.moved(Location((0, 0, z_from - outline.center().Z))), amount=PLATE_Z[1] - z_from)
    body = body - recess
    # プレートを留めるネジ: トップにタップ（下穴）、頭の逃げ
    for x, y in TAB_HOLES:
        body -= cyl(x, y, PLATE_Z[1], PLATE_Z[1] + M2_TAP_DEPTH + 0.5, M2_TAP_DRILL)
        if option == 1:
            body -= cyl(x, y, zs - TAB_HEAD_RELIEF[1], zs, TAB_HEAD_RELIEF[0])        # ボトムに頭の逃げ
        else:
            body -= cyl(x, y, zs, PLATE_Z[0], TAB_HEAD_RELIEF[0])                     # トップに下から通す穴
    # トップとボトムの留めネジ
    for x, y in JOIN_SCREWS:
        body -= cyl(x, y, zs, zs + M2_TAP_DEPTH + 0.5, M2_TAP_DRILL)                   # トップにタップ
        body -= cyl(x, y, CASE_BOTTOM_Z, zs, M2_CLEAR)                                # ボトムにバカ穴
        if option == 1:
            body -= cyl(x, y, CASE_BOTTOM_Z, CASE_BOTTOM_Z + CBORE[1], CBORE[0])      # 座ぐり
        else:
            h = CSINK_D / 2                                                           # 90° 皿もみ
            body -= Pos(x, y, CASE_BOTTOM_Z) * Cone(CSINK_D / 2, 0.01, h, align=None).moved(Location((0, 0, h / 2)))
    top = body & Pos(0, 0, zs + 50) * Box(400, 200, 100)
    bottom = body & Pos(0, 0, zs - 50) * Box(400, 200, 100)
    top.label, bottom.label = "Top", "Bottom"
    return top, bottom


# ---------------------------------------------------------------------------
plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
COL = {"top": "#3f7d4f", "bottom": "#8fbf98", "pcb": "#2b2b2b", "plate": "#9aa4ad",
       "switch": "#c9a227", "cap": f"#{kp.KEYCAP_COLOR_HEX:06X}"}


def section(shape, x):
    try:
        r = shape & (Plane.YZ.offset(x) * Rectangle(1000, 1000))
    except Exception:
        return []
    polys = []
    for f in r.faces():
        for w in [f.outer_wire()] + list(f.inner_wires()):
            polys.append([(q.Y, q.Z) for q in (w.position_at(t / 150) for t in range(151))])
    return polys


switches = Compound([s for s in kp.build_switches()])
caps = Compound([c[-1] for c in kp.build_keycaps()])


def draw(ax, top, bottom, x, title, xlim, ylim=(-4, 25)):
    for name, s in [("bottom", bottom), ("top", top), ("pcb", board), ("plate", plate),
                    ("switch", switches), ("cap", caps)]:
        for poly in section(s, x):
            ax.add_patch(Polygon(poly, closed=True, fc=COL[name], ec="black", lw=0.35, alpha=0.9))
    ax.set_aspect("equal"); ax.set_xlim(*xlim); ax.set_ylim(*ylim)
    ax.grid(True, lw=0.3)
    ax.set_title(title, fontsize=9)
    ax.set_xlabel("Y [mm]"); ax.set_ylabel("Z [mm]")


models = {}
for opt in (1, 2):
    top, bottom = build(opt)
    models[opt] = (top, bottom)
    export_step(Compound(label=f"split{opt}", children=[top, bottom]), OUT / f"split{opt}.step")
    print(f"案{opt}（分割 z={SPLITS[opt]}）: トップ 高さ {top.bounding_box().size.Z:.2f} mm, "
          f"{top.volume * DENSITY_AL:.0f} g / ボトム 高さ {bottom.bounding_box().size.Z:.2f} mm, "
          f"{bottom.volume * DENSITY_AL:.0f} g")
    v = (top & plate).volume + (bottom & plate).volume
    print(f"   プレート × ケースの重なり: {v:.2f} mm³")

fig, axs = plt.subplots(2, 3, figsize=(18, 8.5), gridspec_kw={"width_ratios": [2.4, 1, 1]})
for row, opt in enumerate((1, 2)):
    top, bottom = models[opt]
    zs = SPLITS[opt]
    name = f"案{opt}: 分割 z={zs}"
    draw(axs[row][0], top, bottom, -104.78, f"{name} — 断面 x=-104.8（全体）", (-62, 62))
    draw(axs[row][1], top, bottom, 38.1, "タブの位置 x=38.1（奥側）: プレートを留めるネジ", (30, 60))
    draw(axs[row][2], top, bottom, 66.7, "留めネジの位置 x=66.7（奥側）", (30, 60))
    for ax in axs[row]:
        ax.axhline(zs, color="purple", ls=":", lw=0.9)
handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in COL]
fig.legend(handles, ["トップケース", "ボトムケース", "PCB", "プレート", "スイッチ", "キーキャップ"],
           loc="lower center", ncol=6, fontsize=9)
fig.suptitle("トップとボトムの分割の比較（紫の点線 = 合わせ目）", fontsize=12)
fig.tight_layout(rect=(0, 0.04, 1, 0.97))
fig.savefig(IMG / "split_compare_section.png", dpi=130)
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


def add(ax, shape, color, alpha=1.0):
    t = tris(shape)
    if not t:
        return
    base = np.array(matplotlib.colors.to_rgb(color))
    light = np.array([-0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
    fcs = []
    for tri in t:
        a, b, c = (np.array(v) for v in tri)
        n = np.cross(b - a, c - a); ln = np.linalg.norm(n)
        k = 0.5 + 0.5 * abs(n @ light) / ln if ln > 0 else 0.8
        fcs.append((*np.clip(base * k, 0, 1), alpha))
    ax.add_collection3d(Poly3DCollection(t, facecolors=fcs, edgecolors="none"))


for opt in (1, 2):
    top, bottom = models[opt]
    zs = SPLITS[opt]
    fig = plt.figure(figsize=(18, 7.5))
    ax1 = fig.add_subplot(121, projection="3d", proj_type="ortho")
    add(ax1, top, COL["top"])
    ax1.view_init(elev=-38, azim=-58)          # 下から見上げる
    ax1.set_title(f"トップ（下から見た図、高さ {top.bounding_box().size.Z:.1f}mm）\n"
                  "プレートの受け・タブのネジ穴・留めネジのタップ", fontsize=11)
    ax2 = fig.add_subplot(122, projection="3d", proj_type="ortho")
    add(ax2, bottom, COL["bottom"])
    ax2.view_init(elev=38, azim=-58)
    ax2.set_title(f"ボトム（上から見た図、高さ {bottom.bounding_box().size.Z:.1f}mm）\n"
                  "留めネジの穴" + ("・タブのネジの頭の逃げ" if opt == 1 else ""), fontsize=11)
    for ax in (ax1, ax2):
        ax.set_xlim(-140, 140); ax.set_ylim(-62, 62); ax.set_zlim(-5, 20)
        ax.set_box_aspect((280, 124, 25))
        ax.set_axis_off()
    fig.suptitle(f"案{opt}: 分割 z={zs}", fontsize=13)
    fig.tight_layout()
    fig.savefig(IMG / f"split{opt}_parts.png", dpi=120)
    plt.close(fig)
print("saved:", sorted(p.name for p in IMG.glob("split*.png")), sorted(p.name for p in OUT.glob("*.step")))
