"""ドーターボード（TheFly V4.2）の配置案 A / B を比較する。

  案A: PCB の床（z=0）より下、ボトムケースのくさび部分に置く
  案B: 背面ベゼル（20mm 幅）の中に、PCB とほぼ同じ高さで置く

どちらも USB は背面の中央（x=0）から出す。
このスクリプトは「比較用の概念モデル」を作るだけで、ケースの本番モデルではない。

出力:
  標準出力              : 傾斜の下限、ケーブル長、分割高さ、USB 穴の位置などの数値
  out/img/dbA_*.png     : 案A の断面図・上から見た図・斜めから見た図
  out/img/dbB_*.png     : 案B の同じもの
  out/img/db_compare_section.png : 2 案の断面（x=0）を並べた図

実行: cd case && uv run python checks/daughterboard_layout.py
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle as MRect
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (Box, Compound, Location, Plane, Polyline, Rectangle, Pos, Rot,
                       import_step, extrude, make_face, Axis)

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out/img"
OUT.mkdir(parents=True, exist_ok=True)

# ============================================================================
# パラメータ（単位 mm, 角度は度）。座標は wall.step と同じ（PCB 水平、Y+ が奥）
# ============================================================================
# --- 今のケース（wall.step から読み取った値。変えない） ---
CASE_X = 134.8            # 外形 x 半幅
CASE_Y = 58.6             # 外形 y 半幅（背面 = +58.6）
CASE_TOP_Z = 15.73        # 上面
POCKET_X = 114.8          # ポケット x 半幅
POCKET_Y = 38.6           # ポケット y 半幅
FLOOR_Z = 0.0             # ポケットの床
FRONT_BOTTOM_Z = -2.0     # 手前の下の角（ここを固定して傾斜を変える = 手前の高さを保つ）
PCB_BOTTOM_Z = 3.0
PLATE_Z = (8.1, 9.6)
TAB_Y = 41.1              # プレートのネジ穴の y（±）
TAB_OUTER_Y = 44.1        # タブの先端
TAB_X = (38.1, 95.25)     # プレートのネジ穴の x（±）

# --- 分割 ---
SPLIT_Z = 8.1             # トップ/ボトムの分割面 = プレートの下面（両案共通の提案）

# --- J2（PCB 裏、Pico-EZmate 78171-0004）---
J2_WIRE_X = 68.87         # 電線が出る側の端（固定金具側 = -X 向きに出る。データシート嵌合図より）
J2_Y = 2.38               # コネクタ中心（ピンの並びの中心）
MATED_H = 1.55            # 嵌合高さ（78171 データシート 2/3 の嵌合図）
WIRE_FROM_BOARD = 0.9     # 基板面から電線中心までの距離（嵌合図からの読み取り。目安）

# --- ドーターボード（TheFly V4.2 STEP の値） ---
DB_HALF_X = 11.79         # 基板 23.57 / 2
DB_Y_MIN, DB_Y_MAX = -4.15, 4.15     # 基板（ローカル）
DB_USB_FRONT = 4.38       # USB-C の先端（ローカル y。+Y 向き）
DB_USB_Z = (0.6, 4.9)     # USB-C シェル（基板下面基準）
DB_CONN_Y_OPEN = -3.39    # 裏面コネクタの電線が出る側（★仮定: USB と反対の -Y 側）
DB_HOLES_X = (-8.4, 10.6) # 取り付け穴 Ø2.2
USB_RECESS = 1.5          # 背面の外側の面から USB-C の先端までの引っ込み（ポケットの奥の壁を 1.2mm 残すため）

# --- USB の穴（プラグのモールド部が入る大きさ。仮の値） ---
USB_OPEN_W = 12.5
USB_OPEN_H = 7.0

# --- ケーブル（★未確認の値を含む） ---
CABLE_TOTAL = 100.0       # ケーブルの長さ
HOUSING_LEN = 3.5         # 78172 ハウジングの電線方向の長さ（100mm が全長なら両端分を引く）
CABLE_W = 2.6             # 4 本の電線を平らに並べた幅（電線 Ø0.6 と仮定）
CABLE_T = 0.6             # 同じく厚み
BEND_R = 3.0              # 電線の最小の曲げ半径（目安）

# --- ケースの肉厚など（設計値。JLCCNC の最小値 0.8mm より厚めにとる） ---
T_BOTTOM = 2.0            # 底の最小の厚み
T_LIP = 2.0               # USB の穴の下に残す厚み
DB_CLEAR = 0.5            # ドーターボードまわりの隙間
CHANNEL_W = 5.0           # ケーブル溝の幅

# --- 案ごとの設定 ---
@dataclass
class Plan:
    key: str
    name: str
    db_z: float           # ドーターボード基板の下面の z
    pocket_front_y: float # ドーターボード用ポケットの手前の端
    render_tilt: float = 0.0  # 図を描く傾斜（計算後に決める）


# 案A: USB シェルの上端が床（z=0）より少し下になる高さ
PLAN_A = Plan("A", "案A: 床より下", db_z=-5.0, pocket_front_y=43.5)
# 案B: USB の穴の上端が分割面（z=8.1）にちょうど来る高さ → 穴はボトムの上面から削れる切り欠きになる
PLAN_B = Plan("B", "案B: 背面ベゼルの中", db_z=SPLIT_Z - USB_OPEN_H / 2 - sum(DB_USB_Z) / 2,
              pocket_front_y=48.5)
B_RENDER_TILT = 3.0       # 案B は DB による下限がないので、図は 3° で描く（好みで変えられる）

# ============================================================================


def db_y_center() -> float:
    return CASE_Y - USB_RECESS - DB_USB_FRONT


def usb_center_z(p: Plan) -> float:
    return p.db_z + sum(DB_USB_Z) / 2


def usb_open_z(p: Plan) -> tuple[float, float]:
    c = usb_center_z(p)
    return c - USB_OPEN_H / 2, c + USB_OPEN_H / 2


def db_lowest_z(p: Plan) -> float:
    """ドーターボードの裏のコネクタ＋ケーブルのプラグの下端"""
    return p.db_z - MATED_H


def db_pocket_floor(p: Plan) -> float:
    return min(FLOOR_Z, db_lowest_z(p) - DB_CLEAR)


def z_bottom(y: float, tilt: float) -> float:
    """底面の z（手前の下の角を固定して傾ける）"""
    return FRONT_BOTTOM_Z - (y + CASE_Y) * math.tan(math.radians(tilt))


def min_tilt(p: Plan) -> tuple[float, str]:
    """底の厚みを確保できる最小の傾斜と、それを決めている部分"""
    needs = [
        (-POCKET_Y, FLOOR_Z - T_BOTTOM, "ポケットの床（手前）"),
        (POCKET_Y, FLOOR_Z - T_BOTTOM, "ポケットの床（奥）"),
        (p.pocket_front_y, db_pocket_floor(p) - T_BOTTOM, "ドーターボード用ポケットの底"),
        (CASE_Y, usb_open_z(p)[0] - T_LIP, "USB の穴の下の縁"),
    ]
    best, why = 0.0, "制約なし"
    for y, zreq, label in needs:
        need = FRONT_BOTTOM_Z - zreq        # 下げなければならない量
        if need <= 0:
            continue
        t = math.degrees(math.atan(need / (y + CASE_Y)))
        if t > best:
            best, why = t, label
    return best, why


def heights(tilt: float) -> tuple[float, float]:
    """机に置いたときの手前・奥の高さ（ゴム足なし）"""
    th = math.radians(tilt)
    front = (CASE_TOP_Z - FRONT_BOTTOM_Z) * math.cos(th)
    back = 2 * CASE_Y * math.sin(th) + (CASE_TOP_Z - FRONT_BOTTOM_Z) * math.cos(th)
    return front, back


# ---------------------------------------------------------------------------
# ケーブルの経路（平面は Dubins RSR: 右回りの円弧 → 直線 → 右回りの円弧）
# ---------------------------------------------------------------------------
def dubins_rsr(p0, h0, p1, h1, r):
    def rn(h):  # 右側の法線
        return (math.sin(h), -math.cos(h))
    c0 = (p0[0] + r * rn(h0)[0], p0[1] + r * rn(h0)[1])
    c1 = (p1[0] + r * rn(h1)[0], p1[1] + r * rn(h1)[1])
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    straight = math.hypot(dx, dy)
    phi = math.atan2(dy, dx)
    a0 = (h0 - phi) % (2 * math.pi)
    a1 = (phi - h1) % (2 * math.pi)
    pts = []
    for i in range(21):                     # 最初の円弧
        h = h0 - a0 * i / 20
        pts.append((c0[0] - r * rn(h)[0], c0[1] - r * rn(h)[1]))
    for i in range(21):                     # 最後の円弧
        h = phi - a1 * i / 20
        pts.append((c1[0] - r * rn(h)[0], c1[1] - r * rn(h)[1]))
    return r * (a0 + a1) + straight, pts, (math.degrees(a0), math.degrees(a1))


def s_curve_extra(dz: float, r: float) -> float:
    """高さ dz を S 字に曲げて上り下りするときに、平面の長さに足される分"""
    dz = abs(dz)
    if dz < 1e-6:
        return 0.0
    if dz <= 2 * r:
        a = math.acos(1 - dz / (2 * r))
        return 2 * r * a - 2 * r * math.sin(a)
    return math.pi * r + dz - 4 * r


@dataclass
class CableResult:
    planar: float
    extra_j2: float
    extra_db: float
    total_wire: float
    pts: list
    turns: tuple


def cable(p: Plan) -> CableResult:
    start = (J2_WIRE_X, J2_Y)
    end = (0.0, db_y_center() + DB_CONN_Y_OPEN)
    planar, pts, turns = dubins_rsr(start, math.pi, end, math.pi / 2, BEND_R)
    lay_z = FLOOR_Z + CABLE_T / 2                     # 床に沿わせたときの電線中心
    j2_wire_z = PCB_BOTTOM_Z - WIRE_FROM_BOARD
    db_wire_z = p.db_z - WIRE_FROM_BOARD
    ex_j2 = s_curve_extra(j2_wire_z - lay_z, BEND_R)
    ex_db = s_curve_extra(db_wire_z - lay_z, BEND_R) if db_wire_z > lay_z else \
        s_curve_extra(db_wire_z - lay_z, BEND_R)
    return CableResult(planar, ex_j2, ex_db, planar + ex_j2 + ex_db, pts, turns)


# ---------------------------------------------------------------------------
# 部品の読み込み
# ---------------------------------------------------------------------------
asm = import_step(ROOT / "data/step/wall.step")
P = {c.label: c for c in asm.children}
plate = Compound(P["TopPlate_v2"].solids())
pcb_asm = P["PCB_v1"]
board = Compound([c for c in pcb_asm.children if c.label.startswith("ACUITY47_PCB")][0].solids())
pcb_parts = []   # (名前, bbox) 裏面部品
for c in pcb_asm.children:
    n = c.label.split(":")[0]
    if n.startswith("ACUITY47_PCB"):
        continue
    bb = Compound(c.solids()).bounding_box()
    pcb_parts.append((n, bb))
db_raw = Compound(import_step(ROOT / "data/step/TheFly_DaughterBoard_V4.2.step").solids())
stab = Compound(import_step(ROOT / "data/step/stabilizer_2u.step").solids())


def db_placed(p: Plan):
    return db_raw.moved(Location((0, db_y_center(), p.db_z)))


def cable_clearance(res: CableResult):
    """床に沿わせた電線と、上にある PCB 裏の部品との最小の隙間"""
    half = CABLE_W / 2 + 0.3
    worst = (99.0, "")
    hits = set()
    for n, bb in pcb_parts:
        if n.startswith("0781710004"):
            continue
        hit = any(bb.min.X - half <= x <= bb.max.X + half and bb.min.Y - half <= y <= bb.max.Y + half
                  for x, y in _dense(res.pts))
        if hit:
            gap = bb.min.Z + PCB_BOTTOM_Z - (FLOOR_Z + CABLE_T)   # 子部品の z は PCB 内の座標
            hits.add(n)
            if gap < worst[0]:
                worst = (gap, n)
    return worst, hits


def _dense(pts, step=0.5):
    out = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        out += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n)]
    return out


# ---------------------------------------------------------------------------
# 概念モデル（比較用。角の R やネジ穴は入れていない）
# ---------------------------------------------------------------------------
def concept_case(p: Plan, tilt: float, res: CableResult):
    zb = z_bottom(CASE_Y, tilt)
    prof = Plane.YZ * Polyline((-CASE_Y, FRONT_BOTTOM_Z), (CASE_Y, zb), (CASE_Y, CASE_TOP_Z),
                               (-CASE_Y, CASE_TOP_Z), close=True)
    body = extrude(make_face(prof), amount=CASE_X, both=True)
    # メインのポケット
    body -= Pos(0, 0, (CASE_TOP_Z + 1) / 2) * Box(2 * POCKET_X, 2 * POCKET_Y, CASE_TOP_Z + 1)
    # プレートの逃げ（プレートの形そのまま）
    body -= plate
    # ドーターボード用ポケット（分割面から下へ）
    y0, y1 = p.pocket_front_y, db_y_center() + DB_Y_MAX + DB_CLEAR
    zf = db_pocket_floor(p)
    body -= Pos(0, (y0 + y1) / 2, (zf + SPLIT_Z) / 2) * Box(2 * (DB_HALF_X + DB_CLEAR), y1 - y0, SPLIT_Z - zf)
    # USB の穴
    oz0, oz1 = usb_open_z(p)
    body -= Pos(0, CASE_Y - 1, (oz0 + oz1) / 2) * Box(USB_OPEN_W, 4, oz1 - oz0)
    # ケーブル溝（ベゼルの中だけ。分割面から床まで）
    for (x0, yy0), (x1, yy1) in zip(res.pts, res.pts[1:]):
        if max(yy0, yy1) < POCKET_Y - 1:
            continue
        L = math.hypot(x1 - x0, yy1 - yy0)
        if L < 1e-6:
            continue
        ang = math.degrees(math.atan2(yy1 - yy0, x1 - x0))
        body -= (Pos((x0 + x1) / 2, (yy0 + yy1) / 2, SPLIT_Z / 2) * Rot(0, 0, ang)
                 * Box(L + CHANNEL_W, CHANNEL_W, SPLIT_Z))
    top = body & Pos(0, 0, 50 + SPLIT_Z) * Box(400, 200, 100)
    bottom = body & Pos(0, 0, -50 + SPLIT_Z) * Box(400, 200, 100)
    return top, bottom


# ---------------------------------------------------------------------------
# 図
# ---------------------------------------------------------------------------
plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
COL = {"top": "#3f7d4f", "bottom": "#7fb08a", "pcb": "#2b2b2b", "plate": "#9aa4ad",
       "db": "#b03a2e", "stab": "#a03a3a", "cable": "#1f5fbf"}


def section(shape, x):
    try:
        r = Compound(shape.solids()) & (Plane.YZ.offset(x) * Rectangle(1000, 1000))
    except Exception:
        return []
    polys = []
    for f in r.faces():
        for w in [f.outer_wire()] + list(f.inner_wires()):
            pts = [w.position_at(t / 200) for t in range(201)]
            polys.append([(q.Y, q.Z) for q in pts])
    return polys


def draw_section_ax(ax, p: Plan, tilt, top, bottom, res, zoom=False):
    items = [("top", top), ("bottom", bottom), ("pcb", board.moved(Location((0, 0, PCB_BOTTOM_Z)))),
             ("plate", plate), ("db", db_placed(p))]
    for name, s in items:
        for poly in section(s, 0.0):
            ax.add_patch(Polygon(poly, closed=True, fc=COL[name], ec="black", lw=0.4, alpha=0.9))
    # 7° の今の底面（比較用）
    ys = [-CASE_Y, CASE_Y]
    ax.plot(ys, [z_bottom(y, 7.0) for y in ys], "--", color="gray", lw=0.8, label="今の底面 (7°)")
    ax.axhline(SPLIT_Z, color="purple", lw=0.8, ls=":", label=f"分割面 z={SPLIT_Z}")
    # プレートのタブ（x=±38.1 にある。投影して点線で描く）
    ax.add_patch(MRect((POCKET_Y, PLATE_Z[0]), TAB_OUTER_Y - POCKET_Y, PLATE_Z[1] - PLATE_Z[0],
                       fill=False, ec="#555", ls="--", lw=0.8))
    ax.plot([TAB_Y], [PLATE_Z[0] - 0.8], marker="^", color="#555", ms=4)
    ax.text(TAB_Y, PLATE_Z[1] + 0.6, "タブ\n(x=±38.1 等)", fontsize=7, ha="center", color="#555")
    # ケーブル（DB 側の最後の部分を描く）
    lay = FLOOR_Z + CABLE_T / 2
    ydb = db_y_center() + DB_CONN_Y_OPEN
    zdb = p.db_z - WIRE_FROM_BOARD
    yb = min(p.pocket_front_y + 0.5, ydb - 2.5)
    ax.plot([POCKET_Y - 8, yb, ydb - 2.5, ydb], [lay, lay, zdb, zdb],
            color=COL["cable"], lw=2, label="ケーブル（x=0 付近）")
    oz0, oz1 = usb_open_z(p)
    ax.annotate(f"USB の穴\nz={oz0:.1f}〜{oz1:.1f}", xy=(CASE_Y, (oz0 + oz1) / 2), xytext=(CASE_Y + 3, oz1 + 3),
                fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))
    ax.set_aspect("equal")
    if zoom:
        ax.set_xlim(25, 66)
        ax.set_ylim(min(z_bottom(CASE_Y, 7.0), z_bottom(CASE_Y, tilt)) - 2, 18)
    else:
        ax.set_xlim(-62, 70)
        ax.set_ylim(-20, 20)
    ax.grid(True, lw=0.3)
    ax.set_xlabel("Y [mm]  (- 手前 / + 奥)")
    ax.set_ylabel("Z [mm]")
    ax.set_title(f"{p.name} — 断面 x=0（傾斜 {tilt:.1f}°）", fontsize=10)


def draw_section(p, tilt, top, bottom, res):
    fig, axs = plt.subplots(1, 2, figsize=(16, 5), gridspec_kw={"width_ratios": [2.2, 1]})
    draw_section_ax(axs[0], p, tilt, top, bottom, res)
    draw_section_ax(axs[1], p, tilt, top, bottom, res, zoom=True)
    axs[1].set_title("背面まわりの拡大", fontsize=10)
    handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in ["top", "bottom", "pcb", "plate", "db"]]
    labels = ["トップケース", "ボトムケース", "PCB", "プレート", "ドーターボード"]
    h2, l2 = axs[0].get_legend_handles_labels()
    axs[0].legend(handles + h2, labels + l2, loc="lower left", fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(OUT / f"db{p.key}_section_x0.png", dpi=130)
    plt.close(fig)


def draw_top(p, res):
    fig, ax = plt.subplots(figsize=(14, 6.5))
    ax.add_patch(MRect((-CASE_X, -CASE_Y), 2 * CASE_X, 2 * CASE_Y, fc="#e8f0ea", ec="black", lw=0.8))
    ax.add_patch(MRect((-POCKET_X, -POCKET_Y), 2 * POCKET_X, 2 * POCKET_Y, fc="white", ec="black", lw=0.6))
    for n, bb in pcb_parts:
        c = "#f0a040" if n.startswith("0781710004") else ("#cccccc" if n.startswith("MX-Hot") else "#999999")
        ax.add_patch(MRect((bb.min.X, bb.min.Y), bb.size.X, bb.size.Y, fc=c, ec="none", alpha=0.8))
    # DB
    yc = db_y_center()
    ax.add_patch(MRect((-DB_HALF_X, yc + DB_Y_MIN), 2 * DB_HALF_X, DB_Y_MAX - DB_Y_MIN, fc=COL["db"], alpha=0.8))
    ax.add_patch(MRect((-4.47, yc + 4.38 - 7.31), 8.94, 7.31, fill=False, ec="white", lw=1))
    ax.add_patch(MRect((-DB_HALF_X - DB_CLEAR, p.pocket_front_y), 2 * (DB_HALF_X + DB_CLEAR),
                       yc + DB_Y_MAX + DB_CLEAR - p.pocket_front_y, fill=False, ec=COL["db"], ls="--"))
    for hx in DB_HOLES_X:
        ax.plot(hx, yc, "o", mfc="white", mec="black", ms=4)
    # プレートのネジ穴
    for tx in TAB_X:
        for sx in (-1, 1):
            for sy in (-1, 1):
                ax.plot(sx * tx, sy * TAB_Y, "x", color="#444", ms=6)
    # ケーブル
    xs, ys = zip(*res.pts)
    ax.plot(xs, ys, color=COL["cable"], lw=2.5, label=f"ケーブル（電線の部分 {res.total_wire:.1f}mm）")
    ax.annotate("J2（電線は -X 向き）", xy=(J2_WIRE_X, J2_Y), xytext=(80, -20), fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=0.6))
    ax.annotate("USB（背面中央）", xy=(0, CASE_Y), xytext=(25, 64), fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=0.6))
    ax.set_aspect("equal")
    ax.set_xlim(-140, 140)
    ax.set_ylim(-62, 70)
    ax.grid(True, lw=0.3)
    ax.legend(loc="lower left", fontsize=8)
    ax.set_title(f"{p.name} — 上から見た図（灰色 = ホットスワップソケット、× = プレートのネジ穴、"
                 f"赤の点線 = ドーターボード用ポケット）", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / f"db{p.key}_top.png", dpi=130)
    plt.close(fig)


def tris(shape, tol=0.4):
    out = []
    for fc in shape.faces():
        try:
            verts, faces = fc.tessellate(tol)
        except AttributeError:      # 細かすぎる面は飛ばす（表示だけの問題）
            continue
        out += [[(verts[i].X, verts[i].Y, verts[i].Z) for i in f] for f in faces]
    return out


def _add(ax, shape, color, alpha=1.0, edge=False):
    t = tris(shape)
    if not t:
        return
    # 面の向きで明るさを変えて、立体感を出す
    import numpy as np
    base = np.array(matplotlib.colors.to_rgb(color))
    light = np.array([-0.4, 0.5, 0.75]); light /= np.linalg.norm(light)
    fcs = []
    for tri in t:
        a, b, c = (np.array(v) for v in tri)
        n = np.cross(b - a, c - a); ln = np.linalg.norm(n)
        k = 0.55 + 0.45 * abs(n @ light) / ln if ln > 0 else 0.8
        fcs.append((*np.clip(base * k, 0, 1), alpha))
    pc = Poly3DCollection(t, facecolors=fcs, edgecolors="none")
    ax.add_collection3d(pc)


def draw_iso(p, tilt, top, bottom, res):
    """左: トップケースを外して、ボトムケースの中（背面まわり）を見る / 右: 背面の外から見る"""
    region = Pos(15, 40, 0) * Box(130, 40, 60)           # x -50〜80, y 20〜60 だけ切り出す
    fig = plt.figure(figsize=(16, 7.5))
    ax = fig.add_subplot(121, projection="3d", proj_type="ortho")
    _add(ax, bottom & region, COL["bottom"])
    _add(ax, db_placed(p), COL["db"])
    _add(ax, board.moved(Location((0, 0, PCB_BOTTOM_Z))) & Pos(45, 10, 0) * Box(70, 60, 60), "#1f5f3a", 0.25)
    xs, ys = zip(*res.pts)
    zs = [FLOOR_Z + CABLE_T / 2] * len(xs)
    zs[0] = PCB_BOTTOM_Z - WIRE_FROM_BOARD
    zs[-1] = p.db_z - WIRE_FROM_BOARD
    ax.plot(xs, ys, zs, color=COL["cable"], lw=3, zorder=10)
    ax.set_xlim(-50, 80); ax.set_ylim(20, 60); ax.set_zlim(-15, 12)
    ax.set_box_aspect((130, 40, 27))
    ax.view_init(elev=40, azim=-115)
    ax.set_axis_off()
    ax.set_title("トップケースと PCB の一部を外して、ボトムケースの中を見る\n（x=-50〜80 の範囲、青 = ケーブル）", fontsize=10)

    ax2 = fig.add_subplot(122, projection="3d", proj_type="ortho")
    reg2 = Pos(0, 45, 0) * Box(90, 30, 60)
    _add(ax2, bottom & reg2, COL["bottom"])
    _add(ax2, top & reg2, COL["top"])
    _add(ax2, db_placed(p), COL["db"])
    ax2.set_xlim(-45, 45); ax2.set_ylim(30, 60); ax2.set_zlim(-15, 17)
    ax2.set_box_aspect((90, 30, 32))
    ax2.view_init(elev=6, azim=80)
    ax2.set_axis_off()
    oz0, oz1 = usb_open_z(p)
    ax2.set_title(f"背面の外から（濃い緑 = トップ、薄い緑 = ボトム）\nUSB の穴 z={oz0:.1f}〜{oz1:.1f}、分割面 z={SPLIT_Z}", fontsize=10)
    fig.suptitle(f"{p.name}（傾斜 {tilt:.1f}°）", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / f"db{p.key}_iso.png", dpi=130)
    plt.close(fig)


# ---------------------------------------------------------------------------
def main():
    results = {}
    for p in (PLAN_A, PLAN_B):
        t_min, why = min_tilt(p)
        tilt = math.ceil(t_min * 2) / 2 if p.key == "A" else B_RENDER_TILT
        p.render_tilt = tilt
        res = cable(p)
        (gap, gap_part), hit_parts = cable_clearance(res)
        oz0, oz1 = usb_open_z(p)
        results[p.key] = (p, t_min, why, tilt, res)
        print(f"\n===== {p.name} =====")
        print(f"ドーターボード基板の下面 z = {p.db_z:.2f}（PCB 下面 z={PCB_BOTTOM_Z}）, "
              f"y 中心 = {db_y_center():.2f}（基板 y {db_y_center()+DB_Y_MIN:.2f}〜{db_y_center()+DB_Y_MAX:.2f}）")
        print(f"USB シェル z = {p.db_z+DB_USB_Z[0]:.2f}〜{p.db_z+DB_USB_Z[1]:.2f}, "
              f"USB の穴 z = {oz0:.2f}〜{oz1:.2f}（分割面 z={SPLIT_Z}）")
        print(f"ドーターボード用ポケット: y {p.pocket_front_y}〜{db_y_center()+DB_Y_MAX+DB_CLEAR:.2f}, "
              f"底 z = {db_pocket_floor(p):.2f}, 深さ（分割面から）= {SPLIT_Z-db_pocket_floor(p):.2f}")
        print(f"タブ（x=±{TAB_X[0]}, 先端 y={TAB_OUTER_Y}）との距離: y 方向 {p.pocket_front_y-TAB_OUTER_Y:+.1f}, "
              f"x 方向 {TAB_X[0]-DB_HALF_X-DB_CLEAR-2.5:.1f}（タブ幅を ±2.5 と見た場合）")
        print(f"傾斜の下限 = {t_min:.2f}°（決めている部分: {why}）→ 図は {tilt:.1f}° で描く")
        for t in (0, 1, 2, 3, 4, 5, 6, 7):
            f, b = heights(t)
            ok = "OK" if t >= t_min - 1e-9 else "×"
            print(f"   {t}°: 手前 {f:.1f} / 奥 {b:.1f} mm  {ok}")
        print(f"ケーブル: 平面 {res.planar:.1f} + J2 側の上下 {res.extra_j2:.1f} + DB 側の上下 {res.extra_db:.1f}"
              f" = {res.total_wire:.1f} mm（曲げ {res.turns[0]:.0f}° / {res.turns[1]:.0f}°）")
        for label, avail in (("100mm が電線だけの長さなら", CABLE_TOTAL),
                             ("100mm が両端のハウジングを含む全長なら", CABLE_TOTAL - 2 * HOUSING_LEN)):
            print(f"   {label}: 使える {avail:.1f} → 余裕 {avail - res.total_wire:+.1f} mm")
        print(f"   床に沿わせた電線と PCB 裏の部品の最小の隙間 = {gap:.2f} mm（{gap_part}）, 下を通る部品: {sorted(hit_parts)}")
        straight = math.hypot(J2_WIRE_X, db_y_center() + DB_CONN_Y_OPEN - J2_Y)
        print(f"   参考: J2 → DB の直線距離 {straight:.1f} mm")

    imgs = {}
    for key, (p, t_min, why, tilt, res) in results.items():
        top, bottom = concept_case(p, tilt, res)
        imgs[key] = (top, bottom)
        draw_section(p, tilt, top, bottom, res)
        draw_top(p, res)
        draw_iso(p, tilt, top, bottom, res)
        print(f"{p.key}: 概念モデルの体積 トップ {top.volume/1000:.0f} cm³ / ボトム {bottom.volume/1000:.0f} cm³"
              f" → A6061 で {(top.volume+bottom.volume)*2.70e-3:.0f} g")

    fig, axs = plt.subplots(2, 1, figsize=(14, 9))
    for ax, key in zip(axs, ("A", "B")):
        p, _, _, tilt, res = results[key]
        draw_section_ax(ax, p, tilt, *imgs[key], res)
    handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in ["top", "bottom", "pcb", "plate", "db"]]
    h2, l2 = axs[0].get_legend_handles_labels()
    axs[0].legend(handles + h2, ["トップケース", "ボトムケース", "PCB", "プレート", "ドーターボード"] + l2,
                  loc="lower left", fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(OUT / "db_compare_section.png", dpi=130)
    plt.close(fig)
    print("saved:", sorted(x.name for x in OUT.glob("db*.png")))


if __name__ == "__main__":
    main()
