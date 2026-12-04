"""ドーターボードをボトムケースの背面ベゼル（中央）に入れる案。

オーナーが out/wall_case_db.step に仮置きした位置（x=0, 基板の中心 y=53.0）をもとにする。
  - そのままだと、裏のケーブル用コネクタの下端が z=-1.95（ケースの底 -2.0 まで 0.05mm）で、
    差したプラグ（かみ合わせの高さ 1.55mm）が底を突き抜ける → 基板を持ち上げる
  - 基板の上の USB の上端は、合わせ目（z=6.4）より下に収める → ボトムだけを削れば入る

ボトムに入れる加工（すべて上から削れる。背面からの段取りは要らない）:
  A. 基板のポケット  : 基板の外形 + 隙間、合わせ目から基板の下面まで
  B. 裏の部品・プラグのポケット: A の中央を、さらに床の近くまで
  C. ケーブルの溝    : B からメインのポケットまで（-Y 方向へまっすぐ）
  D. USB の切り欠き  : 背面の壁に、上が開いた切り欠き（上はトップの下面でふさがる）
  E. M2 のタップ 2 か所: 基板の両端の Ø2.2 の穴（x=±9.5）

build_case.py からも使えるように、加工は cut_bottom() にまとめてある。
単体で実行すると、out/wall_case.step のボトムに加工して、確認と画像の書き出しをする。

出力:
  out/db/wall_case_db_pocket.step  … トップ・ボトム・PCB・プレート・ドーターボード・プラグ・ケーブル（簡略）・ネジ
  out/img/db_pocket_section.png    … 断面図（x=0 / ネジ x=9.5）と背面
  out/img/db_pocket_plan.png       … ボトムのポケットを上から（平面図）

実行: cd case && uv run python src/daughterboard.py
"""
from __future__ import annotations

import math
from pathlib import Path

from build123d import (Box, Color, Compound, Cylinder, Location, Plane, Pos, Rectangle, Rot,
                       export_step, extrude, import_step, offset)

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "case/out"
IMG = OUT / "img"

# ============================================================================
# パラメータ（単位 mm）
# ============================================================================
DB_STEP = ROOT / "data/step/TheFly_DaughterBoard_V4.2.step"   # 基板の下面 z=0、中心 (0,0)、USB は +Y
DB_X, DB_Y = 0.0, 53.0          # 基板の中心（オーナーの仮置きと同じ）
DB_Z = 1.2                      # 基板の下面の高さ（仮置きは -0.5）
SPLIT_Z = 6.4                   # トップとボトムの合わせ目（build_case.py と同じ）
CASE_BOTTOM_Z = -2.0
BACK_Y = 58.6                   # ケースの背面

# ドーターボードの寸法（STEP から読んだ値。確認用に表示する）
DB_HALF = (11.786, 4.15)        # 基板の外形（半分）。両端は R2.286 の丸い耳
DB_HOLES = [(-9.5, 0.0), (9.5, 0.0)]   # Ø2.2（基板の中心から）
DB_BOT_PARTS_HALF_X = 4.41      # 裏の部品が並ぶ範囲（x の半分）
DB_BOT_PARTS_Y = (-3.39, 3.82)  # 同じく y（基板の中心から）

# ケーブル（Pico-EZmate 4 極、78172-0004）。データシート: 幅 5.0、奥行き 3.5、高さ 1.3、かみ合わせの高さ 1.55
PLUG_W, PLUG_D, MATED_H = 5.0, 3.5, 1.55
WIRE_T, WIRE_W = 0.6, 2.8       # 電線 4 本を並べた厚みと幅（仮定。オーナー未確認）

# 加工
CLEAR = 0.3                     # 基板とポケットの壁の隙間（片側）
FLOOR_T = 1.0                   # B・C の下に残す底の厚み → 床 z = -1.0
CORNER_R_A = 2.0                # A の角 R（深さ 5.2 の 1/3 以上）
CORNER_R_B = 2.5                # B・C の角 R（深さ 7.4 の 1/3 以上）
B_HALF_X = 5.8                  # B の幅（半分）。両端の耳（x=±7.2〜11.8）は A の床に載せる
B_Y = (-4.45, 4.25)             # B の y（基板の中心から）
CH_HALF_W = 3.5                 # ケーブルの溝の幅（半分）
CH_Y0 = 36.0                    # 溝の手前の端（メインのポケットの壁 y=38.6 より少し中まで）
USB_NOTCH_W = 9.2               # USB の切り欠きの幅（プラグのシェル 8.4 + 片側 0.4）
USB_NOTCH_MARGIN = 0.4          # プラグのシェルの下と切り欠きの縁の隙間

# ネジ: ウィルコの M2 なべ / トラス。長さ 3mm（基板 1.6 + ねじ込み 1.4）
DB_SCREW_LEN = 3.0
HEAD_D, HEAD_H = 4.5, 1.3       # なべとトラスの両方を包む形（build_case.py と同じ）
M2_TAP_DRILL = 1.6
DRILL_EXTRA = 1.0
# ============================================================================

FLOOR_Z = CASE_BOTTOM_Z + FLOOR_T
BOARD_T = 1.59
USB_CENTER_Z = None             # load_db() で決まる
PLUG_Z = (DB_Z - MATED_H, DB_Z - MATED_H + 1.3)
SCREW_ENGAGE = DB_SCREW_LEN - BOARD_T


def rect(x0, x1, y0, y1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)


def rounded_pocket(face, r):
    """外に出る角（工具が届かない角）を R にする: 内側に r 縮めてから、外側に r 広げる"""
    return offset(offset(face, -r), r)


def slab(face, z0, z1):
    return extrude(face.moved(Location((0, 0, z0))), amount=z1 - z0)


def cyl(x, y, z0, z1, d):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def load_db():
    """ドーターボード（アセンブリのまま）と、USB の差し込み口の高さ"""
    global USB_CENTER_Z
    db = import_step(DB_STEP)
    db.label = "DaughterBoard_TheFly_V4.2"
    db.location = Location((DB_X, DB_Y, DB_Z))
    usb = next(c for c in db.children[0].children if c.label.startswith("HRO"))
    u = Compound(usb.solids()).moved(db.location)
    # 差し込み口のまわり（前の面から 0.5mm 入った所）の断面で、シェルの上下を測る
    ub = u.bounding_box()
    sl = (u & Pos(DB_X, ub.max.Y - 0.5, ub.center().Z) * Box(20, 0.2, 20)).bounding_box()
    USB_CENTER_Z = (sl.min.Z + sl.max.Z) / 2
    return db, u, sl


def cut_bottom(bottom):
    """ボトムに A〜E の加工をする"""
    cx, cy = DB_X, DB_Y
    hx, hy = DB_HALF
    ch = rect(cx - CH_HALF_W, cx + CH_HALF_W, CH_Y0, cy - hy - CLEAR + 1.0)
    a = rect(cx - hx - CLEAR, cx + hx + CLEAR, cy - hy - CLEAR, cy + hy + CLEAR + 0.08) + ch
    b = rect(cx - B_HALF_X, cx + B_HALF_X, cy + B_Y[0], cy + B_Y[1]) + ch
    body = bottom
    body -= slab(rounded_pocket(a, CORNER_R_A), DB_Z, SPLIT_Z + 1)
    body -= slab(rounded_pocket(b, CORNER_R_B), FLOOR_Z, DB_Z + 0.01)
    # USB の切り欠き（壁を前後に貫通、上は合わせ目まで）
    nz0 = USB_CENTER_Z - 1.3 - USB_NOTCH_MARGIN
    body -= Pos(cx, (cy + BACK_Y) / 2 + 2, (nz0 + SPLIT_Z + 1) / 2) * Box(USB_NOTCH_W, BACK_Y - cy, SPLIT_Z + 1 - nz0)
    # タップ
    for hx_, hy_ in DB_HOLES:
        body -= cyl(cx + hx_, cy + hy_, DB_Z - SCREW_ENGAGE - DRILL_EXTRA, DB_Z + 0.01, M2_TAP_DRILL)
    body.label = bottom.label
    body.color = bottom.color
    return body


def screws():
    head = Compound([cyl(0, 0, 0, HEAD_H, HEAD_D), cyl(0, 0, -DB_SCREW_LEN, 0, 2.0)])
    out = []
    for i, (x, y) in enumerate(DB_HOLES):
        s = head.moved(Location((DB_X + x, DB_Y + y, DB_Z + BOARD_T)))
        s.label = f"DBScrew_M2x{DB_SCREW_LEN:g}_pan-or-truss_{i + 1}"
        s.color = Color(0.5, 0.53, 0.56)
        out.append(s)
    return out


def cable(j2_plug_front):
    """ケーブル（簡略）: プラグ 2 個と、床に沿わせた電線の帯。長さも返す"""
    # ドーターボード側のプラグ: コネクタの奥の壁（基板の中心 +1.14）から手前へ 3.5
    hdr_back = DB_Y + 1.14
    p1 = Pos(DB_X, hdr_back - PLUG_D / 2, sum(PLUG_Z) / 2) * Box(PLUG_W, PLUG_D, 1.3)
    jx, jy, jz = j2_plug_front
    p2 = Pos(jx + PLUG_D / 2, jy, jz) * Box(PLUG_D, PLUG_W, 1.3)
    # 電線の通り道（平面）: DB のプラグ → 溝をまっすぐ → メインのポケットに出たら J2 へ斜めに → J2 の手前で向きをそろえる
    pts = [(DB_X, hdr_back - PLUG_D), (DB_X, 37.0), (jx - 7.0, jy), (jx, jy)]
    segs = []
    zc = FLOOR_Z + WIRE_T / 2 + 0.05
    for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
        L = math.hypot(xb - xa, yb - ya)
        ang = math.degrees(math.atan2(yb - ya, xb - xa))
        z = zc if ya > 38.6 else WIRE_T / 2 + 0.02     # 溝の中は溝の床、メインのポケットでは床（z=0）
        segs.append(Pos((xa + xb) / 2, (ya + yb) / 2, z) * Rot(0, 0, ang) * Box(L, WIRE_W, WIRE_T))
    plan = sum(math.hypot(xb - xa, yb - ya) for (xa, ya), (xb, yb) in zip(pts, pts[1:]))
    rise = abs(PLUG_Z[0] + 0.65 - zc) + abs(jz - (WIRE_T / 2))   # 上り下りの分（ざっくり）
    parts = []
    for i, s in enumerate([p1, p2] + segs):
        s.label = ["Plug_DB", "Plug_J2"][i] if i < 2 else f"Wire_{i - 1}"
        s.color = Color(0.95, 0.95, 0.95) if i < 2 else Color(0.85, 0.2, 0.2)
        parts.append(s)
    return parts, plan + rise, pts


# ============================================================================
if __name__ == "__main__":
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import PathPatch, Polygon
    from matplotlib.path import Path as MPath
    from build123d import GeomType

    (OUT / "db").mkdir(exist_ok=True)
    asm = import_step(OUT / "wall_case.step")
    P = {c.label: c for c in asm.children}
    top0, bottom0 = Compound(P["Top"].solids()), Compound(P["Bottom"].solids())
    top0.label, bottom0.label = "Top", "Bottom"
    top0.color = bottom0.color = Color(0x3F / 255, 0x7D / 255, 0x4F / 255)
    pcb = P["PCB"]
    plate = Compound(P["TopPlate_v2"].solids())

    db, usb, usb_sl = load_db()
    db_shape = Compound(db.solids())
    bottom = cut_bottom(bottom0)
    sc = screws()

    # J2（PCB の裏、開いた側は -X）。プラグはヘッダーの奥の壁から 3.5mm、高さは PCB の下面 − 1.55
    j2 = next(c for c in pcb.children if c.label.startswith("Pico-EZmate"))
    j2b = Compound(j2.solids()).moved(pcb.location).bounding_box()
    j2_front = (j2b.max.X - PLUG_D, j2b.center().Y, 3.0 - MATED_H + 0.65)
    cab, wire_len, route = cable(j2_front)

    def vol(a, b):
        try:
            return (a & b).volume
        except Exception:
            return float("nan")

    pcb_parts = [Compound(c.solids()).moved(pcb.location) for c in pcb.children]
    db_bb = db_shape.bounding_box()
    print(f"ドーターボード: x {db_bb.min.X:.2f}〜{db_bb.max.X:.2f}, y {db_bb.min.Y:.2f}〜{db_bb.max.Y:.2f}, "
          f"z {db_bb.min.Z:.2f}〜{db_bb.max.Z:.2f}")
    print(f"USB の差し込み口: z {usb_sl.min.Z:.2f}〜{usb_sl.max.Z:.2f}（中心 {USB_CENTER_Z:.2f}）, "
          f"前の面 y={usb.bounding_box().max.Y:.2f}（背面から {BACK_Y - usb.bounding_box().max.Y:.2f} 引っ込む）")
    nz0 = USB_CENTER_Z - 1.3 - USB_NOTCH_MARGIN
    print(f"USB の切り欠き: 幅 {USB_NOTCH_W} × 高さ {SPLIT_Z - nz0:.2f}（z {nz0:.2f}〜{SPLIT_Z}、上はトップでふさがる）")
    print(f"ボトムの重さ: {bottom0.volume * 2.7e-3:.0f} g → {bottom.volume * 2.7e-3:.0f} g")
    checks = [
        ("ドーターボード × ボトム", vol(db_shape, bottom)),
        ("ドーターボード × トップ", vol(db_shape, top0)),
        ("DB のプラグ × ボトム", vol(cab[0], bottom)),
        ("電線 × ボトム", sum(vol(s, bottom) for s in cab[2:])),
        ("電線 × PCB と裏の部品", sum(vol(s, p) for s in cab[2:] for p in pcb_parts)),
        ("ネジの頭 × トップ", sum(vol(Compound(s.solids()[:1]), top0) for s in sc)),
        ("ネジの頭 × DB の部品（基板以外）",
         sum(vol(Compound(s.solids()[:1]), Compound(c.solids()).moved(db.location))
             for s in sc for c in db.children[0].children if c.label != "Board")),
    ]
    print("確認:")
    for name, v in checks:
        print(f"  {'OK' if v < 0.01 else 'NG'}  {name}: {v:.2f} mm³")
    print(f"  USB の上端と合わせ目の隙間: {SPLIT_Z - db_bb.max.Z:.2f} mm")
    print(f"  プラグの下と床（B）の隙間: {PLUG_Z[0] - FLOOR_Z:.2f} mm")
    print(f"  背面の壁（A の奥）: {BACK_Y - (DB_Y + DB_HALF[1] + CLEAR + 0.08):.2f} mm、B・C の下の底: {FLOOR_T:.2f} mm")
    tap_bottom = DB_Z - SCREW_ENGAGE - DRILL_EXTRA
    print(f"  タップ: ねじ込み {SCREW_ENGAGE:.2f} mm、下穴の先端 z={tap_bottom:.2f}（底まで {tap_bottom - CASE_BOTTOM_Z:.2f} mm）")
    lo = min(p.bounding_box().min.Z for p in pcb_parts[1:])
    print(f"  PCB の裏の部品の最下点 z={lo:.2f}、床の上の電線の上面 z={WIRE_T + 0.02:.2f}")
    print(f"電線の長さ（J2 のプラグ → DB のプラグ、平面 + 上り下り）: 約 {wire_len:.0f} mm  経路 {[(round(x,1), round(y,1)) for x, y in route]}")

    # --- STEP ---
    assy = Compound(label="wall_case_db_pocket", children=[
        top0, bottom, pcb, P["TopPlate_v2"], db,
        Compound(label="Cable_simplified", children=cab),
        Compound(label="DB_Screws", children=sc),
    ])
    export_step(assy, OUT / "db/wall_case_db_pocket.step")
    print("saved:", OUT / "db/wall_case_db_pocket.step")

    # --- 画像 ---
    plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
    COL = {"bottom": "#8fbf98", "top": "#3f7d4f", "pcb": "#2b2b2b", "db": "#6a3fa0", "cable": "#d03030",
           "screw": "#606870"}
    board = Compound(next(c for c in pcb.children if c.label == "ACUITY47_PCB").solids()).moved(pcb.location)

    def section(shape, plane, uv):
        try:
            r = shape & (plane * Rectangle(1000, 1000))
        except Exception:
            return []
        polys = []
        for f in r.faces():
            for w in [f.outer_wire()] + list(f.inner_wires()):
                pts = []
                for e in w.order_edges():
                    n = 1 if e.geom_type == GeomType.LINE else max(4, int(e.length / 0.15))
                    pts += [e.position_at(t / n) for t in range(n)]
                polys.append([uv(q) for q in pts])
        return polys

    items = [("bottom", bottom), ("top", top0), ("pcb", board), ("db", db_shape),
             ("cable", Compound(cab)), ("screw", Compound(sc))]

    def draw(ax, plane, uv, title, xlim, ylim, xlabel):
        for name, s in items:
            for poly in section(s, plane, uv):
                ax.add_patch(Polygon(poly, closed=True, fc=COL[name], ec="black", lw=0.35, alpha=0.95))
        ax.axhline(SPLIT_Z, color="purple", ls=":", lw=0.9)
        ax.set_aspect("equal"); ax.set_xlim(*xlim); ax.set_ylim(*ylim)
        ax.grid(True, lw=0.3); ax.set_title(title, fontsize=9)
        ax.set_xlabel(xlabel); ax.set_ylabel("Z [mm]")

    yz = lambda q: (q.Y, q.Z)
    xz = lambda q: (q.X, q.Z)
    fig, axs = plt.subplots(1, 3, figsize=(20, 5.2), gridspec_kw={"width_ratios": [1.5, 1, 1.4]})
    draw(axs[0], Plane.YZ.offset(DB_X), yz, "断面 x=0（ドーターボードの中央、USB とケーブル）", (30, 61), (-3, 17), "Y [mm]")
    draw(axs[1], Plane.YZ.offset(DB_X + 9.5), yz, f"断面 x=9.5（M2×{DB_SCREW_LEN:g} で留める）", (44, 61), (-3, 10), "Y [mm]")
    draw(axs[2], Plane.XZ.offset(-(BACK_Y - 0.6)), xz, "背面の壁の断面 y=58.0（USB の切り欠き）", (-16, 16), (-3, 17), "X [mm]")
    handles = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in COL]
    fig.legend(handles, ["ボトム", "トップ", "PCB", "ドーターボード", "ケーブル（簡略）", "ネジ"],
               loc="lower center", ncol=6, fontsize=9)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(IMG / "db_pocket_section.png", dpi=130)
    plt.close(fig)

    # 上から見た図: ボトムを高さごとに切った形（濃いほど深い）+ ドーターボードの外形・穴・ケーブルの通り道
    fig, axs = plt.subplots(1, 2, figsize=(18, 7))
    xy = lambda q: (q.X, q.Y)
    db_board = Compound(next(c for c in db.children[0].children if c.label == "Board").solids()).moved(db.location)
    for k, ax in enumerate(axs):
        for z, fc in [(FLOOR_Z - 0.05, "#3f6f3a"), (FLOOR_Z + 0.05, "#79a872"), (DB_Z - 0.05, "#a9d0a2"), (SPLIT_Z - 0.05, "#e4f0df")]:
            r = bottom & (Plane.XY.offset(z) * Rectangle(1000, 1000))
            for f in r.faces():         # 穴（内側の輪郭）を抜いて塗る
                verts, codes = [], []
                for w in [f.outer_wire()] + list(f.inner_wires()):
                    pts = []
                    for e in w.order_edges():
                        n = 1 if e.geom_type == GeomType.LINE else max(4, int(e.length / 0.15))
                        pts += [(q.X, q.Y) for q in (e.position_at(t / n) for t in range(n))]
                    verts += pts + [pts[0]]
                    codes += [MPath.MOVETO] + [MPath.LINETO] * (len(pts) - 1) + [MPath.CLOSEPOLY]
                ax.add_patch(PathPatch(MPath(verts, codes), fc=fc, ec="#2e5b33", lw=0.5))
        if k == 1:
            for poly in section(db_board, Plane.XY.offset(DB_Z + 0.8), xy):
                ax.add_patch(Polygon(poly, closed=True, fc=COL["db"], ec="black", lw=0.4, alpha=0.55))
            for poly in section(usb, Plane.XY.offset(USB_CENTER_Z), xy):
                ax.add_patch(Polygon(poly, closed=True, fc="#c0c0c0", ec="black", lw=0.4, alpha=0.8))
            for s in cab:
                for poly in section(s, Plane.XY.offset(s.bounding_box().center().Z), xy):
                    ax.add_patch(Polygon(poly, closed=True, fc=COL["cable"], ec="black", lw=0.3, alpha=0.8))
            for s in sc:
                for poly in section(s, Plane.XY.offset(DB_Z + BOARD_T + 0.5), xy):
                    ax.add_patch(Polygon(poly, closed=True, fc=COL["screw"], ec="black", lw=0.3, alpha=0.8))
        ax.axhline(BACK_Y, color="gray", lw=0.6); ax.axhline(38.6, color="gray", lw=0.6, ls="--")
        ax.set_aspect("equal"); ax.set_xlim(-20, 20); ax.set_ylim(33, 61); ax.grid(True, lw=0.3)
        ax.set_xlabel("X [mm]"); ax.set_ylabel("Y [mm]（上が背面）")
    axs[0].set_title(f"ボトムの加工（上から）: 薄い緑 = 上面（合わせ目 z={SPLIT_Z}）、中 = A の床 z={DB_Z}（基板が載る）、やや濃い緑 = メインの床 z=0、"
                     f"濃い緑 = B・C の床 z={FLOOR_Z}", fontsize=9)
    axs[1].set_title("ドーターボード（紫）・USB（灰）・ケーブル（赤）・ネジ を入れた状態", fontsize=9)
    fig.tight_layout()
    fig.savefig(IMG / "db_pocket_plan.png", dpi=130)
    plt.close(fig)
    print("saved:", IMG / "db_pocket_section.png", IMG / "db_pocket_plan.png")
