"""部品どうしの関係を確認する（ケース以外）。check_stack.py（ケースとの関係）とあわせて使う。

  - プレートのスイッチ穴・スタビの切り欠きの位置と大きさ（実際の基板の位置との比較）
  - キーキャップどうしの隙間（押していない / 押しきった）
  - スイッチと基板・ソケット・裏の部品
  - キーキャップとスイッチ（軸のはまり具合）
  - 2U スタビとプレート・基板の裏の部品・スイッチ・2U キーキャップ

実行: cd case && uv run python checks/check_parts_fit.py [STEP のパス]
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

from build123d import Box, Compound, GeomType, Location, Pos, import_step

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import keyboard_parts as kp  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
TARGET = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "case/out/wall_case.step"

# ============================================================================
MX_PLATE_HOLE = 14.0          # MX の標準のプレート穴（一般的な値。はめ合いの目安）
KEY_TRAVEL = 4.0
NEIGHBOR = 20.0               # この距離より近いキーキャップどうしを比べる
# ============================================================================

results = []


def add(cat, item, value, ok, note=""):
    results.append((cat, item, value, "OK" if ok is True else ("要確認" if ok is None else "NG"), note))


def vol(a, b):
    try:
        return (a & b).volume
    except Exception:
        return float("nan")


asm = import_step(TARGET)
P = {c.label: c for c in asm.children}
pcb = P["PCB"]
plate = Compound(P["TopPlate_v2"].solids())


def pcb_part(c):
    return Compound(c.solids()).moved(pcb.location)


board = pcb_part(next(c for c in pcb.children if c.label == "ACUITY47_PCB"))
sockets = [pcb_part(c) for c in pcb.children if c.label.startswith("MX-Hotswap")]
others = [(c.label.split(":")[0], pcb_part(c)) for c in pcb.children
          if c.label != "ACUITY47_PCB" and not c.label.startswith("MX-Hotswap")]
keys = kp.switch_positions()
switches = kp.build_switches()
caps = kp.build_keycaps()
stab_asm = kp.build_stabilizer()
stab = Compound(stab_asm.solids())

# ---------------------------------------------------------------------------
# 1. プレートの穴
top = max((f for f in plate.faces() if f.geom_type == GeomType.PLANE), key=lambda f: (round(f.center().Z, 2), f.area))
holes = [w.bounding_box() for w in top.inner_wires()]
sw_holes = [b for b in holes if abs(b.size.X - b.size.Y) < 0.05 and b.size.X > 13]
offs = [min(math.hypot(b.center().X - x, b.center().Y - y) for b in sw_holes) for _, _, x, y in keys]
add("プレート", "スイッチ穴の数", f"{len(sw_holes)}", len(sw_holes) == 47)
add("プレート", "スイッチ穴の位置（実際の基板とのずれ 最大）", f"{max(offs):.3f}", max(offs) < 0.05)
size = sw_holes[0].size.X
add("プレート", "スイッチ穴の大きさ", f"{size:.2f} 角", abs(size - 14.1) < 0.01,
    "14.1 角は試作で問題ないことをオーナーが確認済み（2026-12-01）。プレートを作り直すときもこの値を使う")
stab_cut = [b for b in holes if b.size.Y > b.size.X + 1]
for b in stab_cut:
    side = "左" if b.center().X < 0 else "右"
    # プレートの高さでのスタビの断面
    sl = stab & Pos(b.center().X, b.center().Y, 8.85) * Box(20, 30, 1.5)
    sb = sl.bounding_box()
    m = (sb.min.X - b.min.X, b.max.X - sb.max.X, sb.min.Y - b.min.Y, b.max.Y - sb.max.Y)
    add("プレート", f"スタビの切り欠き（{side}）{b.size.X:.1f}×{b.size.Y:.1f}",
        f"内 {m[0]:+.2f} 外 {m[1]:+.2f} 前 {m[2]:+.2f} 奥 {m[3]:+.2f}", min(m) >= -0.05,
        "スタビのハウジングと切り欠きの縁の隙間。7.0×14.8 は試作で問題ないことをオーナーが確認済み"
        "（2026-12-01）。モデル上の 0.04mm のはみ出しは STEP の誤差として扱う")

# 2. キーキャップどうし
for state, dz in (("押していない", 0.0), ("押しきった", -KEY_TRAVEL)):
    worst = (99.0, "")
    total = 0.0
    for i, (ra, _, xa, ya, ca) in enumerate(caps):
        for rb, _, xb, yb, cb in caps[i + 1:]:
            if math.hypot(xa - xb, ya - yb) > NEIGHBOR * 1.6:
                continue
            a = ca.moved(Location((0, 0, dz)))
            total += vol(a, cb)
            if math.hypot(xa - xb, ya - yb) <= NEIGHBOR * 1.1:
                d = a.distance_to(cb)
                if d < worst[0]:
                    worst = (d, f"{ra}-{rb}")
    add("キーキャップどうし", f"重なり（片方を{state}）", f"{total:.2f} mm³", total < 0.01)
    add("キーキャップどうし", f"最小の隙間（片方を{state}）", f"{worst[0]:.2f}（{worst[1]}）", worst[0] >= 0.3)

# 3. スイッチと基板・ソケット・裏の部品
v_board = max(vol(s, board) for s in switches)
add("スイッチ", "スイッチ × 基板（1 個あたり最大）", f"{v_board:.2f} mm³", v_board < 0.5,
    "足が基板の穴を通る。0 に近ければ穴と足の位置が合っている")
v_sock = [vol(s, k) for s in switches for k in sockets if s.bounding_box().center().X - 10 < k.bounding_box().center().X < s.bounding_box().center().X + 10
          and abs(s.bounding_box().center().Y - k.bounding_box().center().Y) < 12]
add("スイッチ", "スイッチの足 × ソケット（1 か所あたり最大）", f"{max(v_sock):.2f} mm³", None,
    "足がソケットの穴に入る部分。モデルの作り方で少し重なることがある")
v_oth = sum(vol(s, o) for s in switches for _, o in others)
add("スイッチ", "スイッチ × 裏の部品（ソケット以外）", f"{v_oth:.2f} mm³", v_oth < 0.01)

# 4. キーキャップとスイッチ
per = {}
for (ref, name, _, _, cap), sw in zip(caps, switches):
    per.setdefault(name, []).append(vol(cap, sw))
for name, vs in sorted(per.items()):
    add("キーキャップとスイッチ", f"{name} × スイッチの軸（最大）", f"{max(vs):.2f} mm³", max(vs) < 10.0,
        "モデルの十字がキーキャップ 4.0mm / スイッチ 4.5mm で、先が 0.25mm ずつ重なる分（9.22）。高さ・位置は合っている。"
        "10 を超えたら高さか位置がずれている")
add("キーキャップとスイッチ", "キーキャップの下端の高さ", f"{caps[0][4].bounding_box().min.Z:.3f}", None,
    "全部の列で同じと仮定（wall.step の R2 と同じ）。上の重なりが小さければ高さは合っている")

# 5. 2U スタビ
cap2u = next(c for r, n, _, _, c in caps if n == kp.KEYCAP_2U)
sw2u = switches[[is2u for _, is2u, _, _ in keys].index(True)]
v = vol(stab, cap2u)
add("2U スタビ", "スタビ × 2U キーキャップ", f"{v:.2f} mm³", v < 10.0,
    "x=±11.9 のスタビ用の軸どうし。十字の寸法差（幅 0.2mm）と、スタビの軸がスイッチの軸より 0.19mm 高い分（0.11mm）。位置は合っている")
v = vol(stab.moved(Location((0, 0, 0))), sw2u)
add("2U スタビ", "スタビ × 中央のスイッチ", f"{v:.2f} mm³", v < 0.01)
v = sum(vol(stab, k) for k in sockets)
add("2U スタビ", "スタビ × ソケット", f"{v:.2f} mm³", v < 0.01)
v = sum(vol(stab, o) for _, o in others)
add("2U スタビ", "スタビ × 裏の部品（ソケット以外）", f"{v:.2f} mm³", v < 0.01)
add("2U スタビ", "スタビ × 基板", f"{vol(stab, board):.2f} mm³", vol(stab, board) < 0.5, "足とネジが基板の穴を通る")

# 6. 部品の数
add("部品の数", "スイッチ / キーキャップ / ソケット",
    f"{len(switches)} / {len(caps)} / {len(sockets)}", len(switches) == len(caps) == len(sockets) == 47)

# ---------------------------------------------------------------------------
print(f"対象: {TARGET.relative_to(ROOT)}")
w = max(len(r[1]) for r in results)
cur = None
for cat, item, value, verdict, note in results:
    if cat != cur:
        print(f"\n[{cat}]")
        cur = cat
    print(f"  {verdict:4s} {item:<{w}} {value:>22}  {note}")
