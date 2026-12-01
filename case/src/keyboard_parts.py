"""スイッチ・キーキャップ・2U スタビを、実際の基板（KiCad）の位置に並べる共通の部品。

src/flat_case.py（STEP に入れる）と checks/check_stack.py（干渉の確認）の両方で使う。

- 位置: KiCad の SW1〜SW47 の位置（ドリルデータと一致することを確認済み。ANALYSIS.md 13・14 章）
- スイッチ: data/step/wall.step に置いてある MX_Switch_v2 をコピーする
- キーキャップ: 上の行から R2 / R3 / R4 / Convex、2U は Convex_2u。STEP のままの向き（オーナー確認済み）
- 2U スタビ: 180° 回す（フットプリントが Reverse で、Ø4 の穴が奥にあるため）
- 同じ形はコピーを作らず「位置だけ変えて使い回す」（STEP が大きくならないようにするため）
"""
from __future__ import annotations

import re
from pathlib import Path

from build123d import Color, Compound, Location, import_step

ROOT = Path(__file__).resolve().parents[2]
STEP_DIR = ROOT / "data/step"

# ============================================================================
# パラメータ
# ============================================================================
KICAD_PCB = ROOT / "data/kicad/ACUITY47.kicad_pcb"
KICAD_TO_WALL = (-152.4, 69.06)   # wall_x = kicad_x - 152.4, wall_y = 69.06 - kicad_y
PCB_TOP_Z = 4.6                   # 基板の上面（下面 z=3.0 + 厚み 1.6）

KEYCAP_BOTTOM_Z = 14.985          # キーキャップの下端（wall.step の R2 と同じ。全キー同じと仮定）
KEYCAP_ROT = 0.0                  # 0 = STEP のままの向き（オーナー確認済み）
ROW_PROFILE = {28.58: "R2_1u", 9.53: "R3_1u", -9.52: "R4_1u", -28.57: "Convex_1u"}
KEYCAP_2U = "Convex_2u"
# キーキャップの色: PANTONE 908 C の画面表示用の近似値（colorxs.com より。公式ページは確認できず）
KEYCAP_COLOR_HEX = 0x00AFDB

STAB_ROT = 180.0
# ============================================================================


def switch_positions():
    """[(参照名, 2U か, x, y)] を KiCad から読む"""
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
    out.sort(key=lambda k: int(k[0][2:]))
    assert len(out) == 47, len(out)
    return out


def _hex_color(h):
    return Color(((h >> 16) & 255) / 255, ((h >> 8) & 255) / 255, (h & 255) / 255)


def build_switches():
    """47 個のスイッチ（wall.step の MX_Switch_v2 を各位置へ）"""
    sw_node = {c.label: c for c in import_step(STEP_DIR / "wall.step").children}["MX_Switch_v2"]
    base = Compound(sw_node.solids())
    c0 = base.bounding_box().center()
    out = []
    for ref, _, x, y in switch_positions():
        s = base.moved(Location((x - c0.X, y - c0.Y, 0)))
        s.label = f"Switch_{ref}"
        out.append(s)
    return out


def build_keycaps(color_hex=KEYCAP_COLOR_HEX):
    """47 個のキーキャップ。行ごとのプロファイル、色つき"""
    color = _hex_color(color_hex)
    base = {}
    for name in set(ROW_PROFILE.values()) | {KEYCAP_2U}:
        s = Compound(import_step(STEP_DIR / f"{name}.step").solids())
        b = s.bounding_box()
        # 中心を原点、下端を KEYCAP_BOTTOM_Z に置いた形を 1 つ作り、それを使い回す
        base[name] = s.moved(Location((-b.center().X, -b.center().Y, KEYCAP_BOTTOM_Z - b.min.Z)))
    out = []
    for ref, is2u, x, y in switch_positions():
        name = KEYCAP_2U if is2u else ROW_PROFILE[min(ROW_PROFILE, key=lambda r: abs(r - y))]
        cap = base[name].moved(Location((x, y, 0), (0, 0, KEYCAP_ROT)))
        cap.label = f"Keycap_{ref}_{name}"
        cap.color = color
        out.append((ref, name, x, y, cap))
    return out


def build_stabilizer():
    """2U スタビ（STEP の z=0 を基板の上面に合わせ、180° 回す）"""
    x, y = next((x, y) for _, is2u, x, y in switch_positions() if is2u)
    # 取り込んだアセンブリをそのまま使う（包み直すと中の共有された形が展開されて STEP が 3 倍になる）
    s = import_step(STEP_DIR / "stabilizer_2u.step")
    s.location = Location((x, y, PCB_TOP_Z), (0, 0, STAB_ROT))
    s.label = "Stabilizer_2U"
    return s
