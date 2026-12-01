"""ケースの底・PCB・プレート・スイッチ・キーキャップ・2U スタビの位置関係を確認する。

対象のモデル（既定は傾斜 0° の版）を読み込み、47 キー分のスイッチとキーキャップを KiCad の位置に並べて、
  - 重なり（干渉）の体積
  - 隙間（最小距離）
  - 高さの関係（MX の標準寸法との比較）
を調べる。キーキャップは「押していない状態」と「いちばん下まで押した状態（4.0mm 下）」の両方で確認する。

出力: 標準出力に結果の表、out/img/stack_*.png に断面図
実行: cd case && uv run python checks/check_stack.py [STEP のパス]
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

from build123d import Box, Compound, Location, Plane, Pos, Rectangle, import_step

ROOT = Path(__file__).resolve().parents[2]
STEP_DIR = ROOT / "data/step"
IMG = ROOT / "case/out/img"
IMG.mkdir(parents=True, exist_ok=True)

# ============================================================================
# パラメータ
# ============================================================================
TARGET = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "case/out/wall_flat.step"
KICAD_PCB = ROOT / "data/kicad/ACUITY47.kicad_pcb"
KICAD_TO_WALL = (-152.4, 69.06)   # wall_x = kicad_x - 152.4, wall_y = 69.06 - kicad_y

PCB_BOTTOM_Z = 3.0
PCB_TOP_Z = 4.6
FLOOR_Z = 0.0                     # ポケットの床
POCKET = (114.8, 38.6)            # ポケットの半幅 (x, y)

KEYCAP_BOTTOM_Z = 14.985          # 置いてある R2 キーキャップの下端（全キー同じと仮定）
KEY_TRAVEL = 4.0                  # MX スイッチの全ストローク
# 行ごとのキーキャップ（行の y → STEP ファイル）。上の行から R2 / R3 / R4 / Convex と仮定
ROW_PROFILE = {28.58: "R2_1u", 9.53: "R3_1u", -9.52: "R4_1u", -28.57: "Convex_1u"}
KEYCAP_2U = "Convex_2u"
KEYCAP_ROT = float(__import__("os").environ.get("KEYCAP_ROT", 0))   # キーキャップの向き（0 = STEP のまま = wall.step の R2 と同じ）
STAB_ROT = 180                    # 2U フットプリントが Reverse（Ø4 の穴が奥）→ ワイヤーが奥に来る向き

# 目安（MX の一般的な寸法・この設計で決めた値）
MX_PLATE_TOP_TO_PCB_TOP = 5.0     # プレート上面〜PCB 上面
MIN_GAP_FLOOR = 0.5               # PCB 裏の部品と床の隙間の目安
MIN_GAP_KEYCAP_WALL = 0.5         # キーキャップとケースの壁の隙間の目安
# ============================================================================


def load_switch_positions():
    txt = KICAD_PCB.read_text()
    out = []
    for blk in re.split(r"\n\t\(footprint ", txt)[1:]:
        ref = re.search(r'\(property "Reference" "(SW\d+)"', blk)
        at = re.search(r"\n\t\t\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)", blk)
        if ref and at:
            name = blk.split('"')[1]
            x = float(at.group(1)) + KICAD_TO_WALL[0]
            y = KICAD_TO_WALL[1] - float(at.group(2))
            out.append((ref.group(1), "2U" in name, round(x, 3), round(y, 3)))
    return out


def solids(shape):
    return Compound(shape.solids())


def overlap(a, b):
    try:
        return (a & b).volume
    except Exception:
        return float("nan")


def gap(a, b):
    try:
        return a.distance_to(b)
    except Exception:
        return float("nan")


results = []   # (区分, 項目, 値, 判定, メモ)


def add(cat, item, value, ok, note=""):
    results.append((cat, item, value, "OK" if ok is True else ("要確認" if ok is None else "NG"), note))


# ---------------------------------------------------------------------------
asm = import_step(TARGET)
P = {c.label: c for c in asm.children}
case = solids(P["SOLID"])
pcb_asm = P["PCB"] if "PCB" in P else P["PCB_v1"]
def child_solids(c):
    """PCB の子部品を、親（PCB_v1）の位置を反映した座標で取り出す"""
    return Compound(c.solids()).moved(pcb_asm.location)


board = child_solids([c for c in pcb_asm.children if c.label.startswith("ACUITY47_PCB")][0])
plate = solids(P["TopPlate_v2"])
sw0 = solids(P["MX_Switch_v2"])
cap0 = P["R2_1u_v2"].bounding_box()
sw0_c = sw0.bounding_box().center()

keys = load_switch_positions()
assert len(keys) == 47, len(keys)

# スイッチ（置いてある 1 個を各位置にコピー）
switches = [sw0.moved(Location((x - sw0_c.X, y - sw0_c.Y, 0))) for _, _, x, y in keys]

# キーキャップ
cap_src = {}
for name in set(ROW_PROFILE.values()) | {KEYCAP_2U}:
    s = solids(import_step(STEP_DIR / f"{name}.step"))
    cap_src[name] = (s, s.bounding_box().center(), s.bounding_box().min.Z)
caps = []
for ref, is2u, x, y in keys:
    name = KEYCAP_2U if is2u else ROW_PROFILE[min(ROW_PROFILE, key=lambda r: abs(r - y))]
    s, c, zmin = cap_src[name]
    cap = s.moved(Location((-c.X, -c.Y, KEYCAP_BOTTOM_Z - zmin)))          # 中心を原点へ
    cap = cap.moved(Location((0, 0, 0), (0, 0, KEYCAP_ROT))).moved(Location((x, y, 0)))
    caps.append((ref, name, x, y, cap))

# 2U スタビ（STEP の z=0 を PCB 上面に合わせる）
x2u, y2u = next((x, y) for _, is2u, x, y in keys if is2u)
stab = solids(import_step(STEP_DIR / "stabilizer_2u.step")).moved(Location((x2u, y2u, PCB_TOP_Z), (0, 0, STAB_ROT)))

# ---------------------------------------------------------------------------
# 1. ケースの底
cb = case.bounding_box()
bottom_faces = [f for f in case.faces() if abs(f.center().Z - cb.min.Z) < 1e-3 and abs(abs(f.normal_at().Z) - 1) < 1e-6]
add("ケース", "底面の z", f"{cb.min.Z:.2f}", len(bottom_faces) >= 1, f"水平な底面 {len(bottom_faces)} 面")
add("ケース", "上面の z / 全体の高さ", f"{cb.max.Z:.2f} / {cb.size.Z:.2f}", True)
add("ケース", "床の下の厚み", f"{FLOOR_Z - cb.min.Z:.2f}", FLOOR_Z - cb.min.Z >= 0.8, "JLCCNC の推奨肉厚 0.8mm 以上")

# 2. PCB
bb = board.bounding_box()
add("PCB", "基板の z", f"{bb.min.Z:.2f}〜{bb.max.Z:.2f}", abs(bb.min.Z - PCB_BOTTOM_Z) < 0.01 and abs(bb.max.Z - PCB_TOP_Z) < 0.01)
for label, g in [("左", bb.min.X + POCKET[0]), ("右", POCKET[0] - bb.max.X),
                 ("手前", bb.min.Y + POCKET[1]), ("奥", POCKET[1] - bb.max.Y)]:
    add("PCB", f"基板と壁の隙間（{label}）", f"{g:.2f}", g >= 0.3)
add("PCB", "基板 × ケースの重なり", f"{overlap(board, case):.1f} mm³", overlap(board, case) < 0.01)
parts = {}
for c in pcb_asm.children:
    n = c.label.split(":")[0]
    if n.startswith("ACUITY47_PCB"):
        continue
    z = child_solids(c).bounding_box().min.Z
    parts[n] = min(z, parts.get(n, 99))
for n, z in sorted(parts.items(), key=lambda kv: kv[1])[:5]:
    add("PCB 裏の部品", f"{n} と床の隙間", f"{z - FLOOR_Z:.2f}", z - FLOOR_Z >= MIN_GAP_FLOOR)
add("PCB 裏の部品", "PCB 全体 × ケースの重なり", f"{overlap(solids(pcb_asm), case):.1f} mm³",
    overlap(solids(pcb_asm), case) < 0.01)

# 3. プレート
pb = plate.bounding_box()
d = pb.max.Z - PCB_TOP_Z
add("プレート", "プレート上面 − PCB 上面", f"{d:.2f}", abs(d - MX_PLATE_TOP_TO_PCB_TOP) < 0.05, "MX の標準は 5.0")
add("プレート", "厚み", f"{pb.size.Z:.2f}", abs(pb.size.Z - 1.5) < 0.01)
v = overlap(plate, case)
add("プレート", "プレート × ケースの重なり", f"{v:.1f} mm³", v < 0.01,
    "タブ（y=±40.0〜44.1）とプレートの縁（y=±38.6〜39.9）が壁に入る。分割のときに受ける形を作る")
add("プレート", "プレートと左右の壁の隙間", f"{POCKET[0] - pb.max.X:.2f}", POCKET[0] - pb.max.X >= 0.2)

# 4. スイッチ
sw_case = sum(overlap(s, case) for s in switches)
sw_plate = max(overlap(s, plate) for s in switches)
sw_floor = min(s.bounding_box().min.Z for s in switches) - FLOOR_Z
add("スイッチ", "47 個 × ケースの重なり（合計）", f"{sw_case:.1f} mm³", sw_case < 0.01)
add("スイッチ", "スイッチ × プレートの重なり（最大）", f"{sw_plate:.2f} mm³", sw_plate < 0.5,
    "プレートの穴とスイッチのはめ合い部。0 に近ければ穴の位置が合っている")
add("スイッチ", "スイッチの足と床の隙間", f"{sw_floor:.2f}", sw_floor >= MIN_GAP_FLOOR)

# 5. キーキャップ（押していない / 押しきった）
edge = [c for c in caps if abs(c[2]) > 100 or abs(c[3]) > 28]   # 外周のキーだけ距離を測る
for state, dz in [("押していない", 0.0), ("押しきった", -KEY_TRAVEL)]:
    vol = sum(overlap(s.moved(Location((0, 0, dz))), case) for *_, s in caps)
    gmin, gref = min((gap(s.moved(Location((0, 0, dz))), case), ref) for ref, _, _, _, s in edge)
    add("キーキャップ", f"47 個 × ケースの重なり（{state}）", f"{vol:.1f} mm³", vol < 0.01)
    add("キーキャップ", f"ケースとの最小の隙間（{state}）", f"{gmin:.2f}（{gref}）", gmin >= MIN_GAP_KEYCAP_WALL)
    vol_p = sum(overlap(s.moved(Location((0, 0, dz))), plate) for *_, s in caps)
    add("キーキャップ", f"キーキャップ × プレート（{state}）", f"{vol_p:.1f} mm³", vol_p < 0.01)
kb_min = min(s.bounding_box().min.Z for *_, s in caps)
kt_max = max(s.bounding_box().max.Z for *_, s in caps)
add("キーキャップ", "キーキャップの下端 − ケース上面", f"{kb_min - cb.max.Z:+.2f}", None,
    "マイナス = キーキャップの下端が縁より下（横から見てスイッチが見えにくい）")
add("キーキャップ", "キーキャップの上端 − ケース上面", f"{kt_max - cb.max.Z:+.2f}", True)
pressed_floor = kb_min - KEY_TRAVEL - pb.max.Z
add("キーキャップ", "押しきったときの下端 − プレート上面", f"{pressed_floor:.2f}", pressed_floor > 0)

# 6. 2U スタビ
st = stab.bounding_box()
add("2U スタビ", "下端（ネジの頭）と床の隙間", f"{st.min.Z - FLOOR_Z:.2f}", st.min.Z - FLOOR_Z >= MIN_GAP_FLOOR)
add("2U スタビ", "スタビ × ケースの重なり", f"{overlap(stab, case):.1f} mm³", overlap(stab, case) < 0.01)
v = overlap(stab, plate)
add("2U スタビ", "スタビ × プレートの重なり", f"{v:.1f} mm³", v < 0.01,
    "スタビの両端（x=±15.4）がプレートに 0.04mm 入る。プレートを作り直すときに切り欠きを広げる")
v = overlap(stab, board)
add("2U スタビ", "スタビ × PCB 基板の重なり", f"{v:.2f} mm³", v < 0.5,
    "足・ネジが基板の穴を通る。0 に近ければ穴の位置が合っている")

# ---------------------------------------------------------------------------
print(f"対象: {TARGET.relative_to(ROOT)}\n")
w = max(len(r[1]) for r in results)
cur = None
for cat, item, value, verdict, note in results:
    if cat != cur:
        print(f"\n[{cat}]")
        cur = cat
    print(f"  {verdict:4s} {item:<{w}} {value:>18}  {note}")

# ---------------------------------------------------------------------------
# 断面図: x=-104.78（左端の列, 4 行）, x=0（2U とスタビ）, y=9.53（左右の壁）
plt.rcParams["font.family"] = ["Hiragino Sans", "sans-serif"]
COL = {"case": "#4f8a5b", "pcb": "#2b2b2b", "plate": "#9aa4ad", "switch": "#c9a227",
       "cap": "#d9d4c7", "stab": "#a03a3a"}


def cut(shape, plane):
    try:
        r = shape & (plane * Rectangle(1000, 1000))
    except Exception:
        return []
    out = []
    for f in r.faces():
        for wre in [f.outer_wire()] + list(f.inner_wires()):
            out.append([wre.position_at(t / 150) for t in range(151)])
    return out


def draw(plane, axis, fname, title, xlim):
    fig, ax = plt.subplots(figsize=(15, 4.8))
    items = [("case", case), ("pcb", solids(pcb_asm)), ("plate", plate), ("stab", stab)]
    items += [("switch", s) for s in switches] + [("cap", s) for *_, s in caps]
    for name, s in items:
        for pts in cut(s, plane):
            ax.add_patch(Polygon([(getattr(p, axis), p.Z) for p in pts], closed=True,
                                 fc=COL[name], ec="black", lw=0.3, alpha=0.85))
    for *_, s in caps:   # 押しきった位置を点線で
        for pts in cut(s.moved(Location((0, 0, -KEY_TRAVEL))), plane):
            ax.add_patch(Polygon([(getattr(p, axis), p.Z) for p in pts], closed=True,
                                 fill=False, ec="#b05030", ls="--", lw=0.6))
    ax.set_aspect("equal"); ax.set_xlim(*xlim); ax.set_ylim(-4, 26)
    ax.grid(True, lw=0.3)
    ax.set_xlabel(f"{axis} [mm]"); ax.set_ylabel("Z [mm]")
    ax.set_title(title + "（点線 = キーを押しきった位置）", fontsize=10)
    hs = [plt.Rectangle((0, 0), 1, 1, fc=COL[k]) for k in COL]
    ax.legend(hs, ["ケース", "PCB", "プレート", "スイッチ", "キーキャップ", "スタビ"], loc="upper left", fontsize=7, ncol=6)
    fig.tight_layout()
    fig.savefig(IMG / fname, dpi=130)
    plt.close(fig)


draw(Plane.YZ.offset(-104.78), "Y", "stack_section_x-105.png", "断面 x=-104.8（左端の列: R2 / R3 / R4 / Convex）", (-62, 62))
draw(Plane.YZ.offset(0.0), "Y", "stack_section_x0.png", "断面 x=0（2U キーとスタビ）", (-62, 62))
draw(Plane.XZ.offset(-9.53), "X", "stack_section_y9.png", "断面 y=9.53（左右の壁）", (-138, 138))
print("\nsaved:", sorted(p.name for p in IMG.glob("stack_*.png")))
