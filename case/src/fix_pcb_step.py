"""KiCad から書き出した PCB の STEP（data/step/ACUITY47.step）を 2 点直して上書きする。

  1. 基板の厚み: 1.51mm（芯材だけ）→ 1.6mm（KiCad の設定どおり）
     基板の下面（z=0）はそのままにして、上面を 1.6 にする（裏の部品の位置は変わらない）。
  2. ホットスワップソケット 47 個を追加する。
     KiCad の 3D モデルの場所が別の PC のパスで書き出されなかったため、
     前の STEP（data/step/wall.step の PCB_v1）にあるソケットをそのまま使う
     （実際の基板の Ø3.0 の穴とのずれは 0.092mm 以内であることを確認済み）。

何度実行しても同じ結果になる（すでに直っていれば何もしない）。
オーナーの許可を得て data/ のファイルを上書きしている（2026-12-01）。

実行: cd case && uv run python src/fix_pcb_step.py
"""
from pathlib import Path

from build123d import Compound, GeomType, export_step, extrude, import_step

# ============================================================================
BOARD_THICKNESS = 1.6
SOCKET_LABEL = "MX-Hotswap-Socket"
BOARD_LABEL = "ACUITY47_PCB"
# ============================================================================

ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / "data/step/ACUITY47.step"
SOCKET_SRC = ROOT / "data/step/wall.step"

src = import_step(TARGET)
kids = list(src.children)
board_node = next(c for c in kids if c.label.endswith("_PCB"))
others = [c for c in kids if c is not board_node]

# --- 1. 基板の厚み ---
board = Compound(board_node.solids())
bb = board.bounding_box()
if abs(bb.size.Z - BOARD_THICKNESS) > 1e-3 or abs(bb.min.Z) > 1e-3:
    bottom = min((f for f in board.faces() if f.geom_type == GeomType.PLANE),
                 key=lambda f: (round(f.center().Z, 3), -f.area))
    assert abs(bottom.center().Z - bb.min.Z) < 1e-3, "下面が見つからない"
    new_board = extrude(bottom, amount=BOARD_THICKNESS, dir=(0, 0, 1))   # 上（+Z）へ押し出す
    print(f"基板の厚み: {bb.size.Z:.3f} → {new_board.bounding_box().size.Z:.3f} mm"
          f"（穴 {len(bottom.inner_wires())} 個）")
else:
    new_board = board
    print("基板の厚み: すでに 1.6mm")
new_board.label = BOARD_LABEL

# --- 2. ホットスワップソケット ---
have = [c for c in others if c.label.startswith(SOCKET_LABEL)]
if have:
    print(f"ソケット: すでに {len(have)} 個ある")
    sockets = []
else:
    old_pcb = {c.label: c for c in import_step(SOCKET_SRC).children}["PCB_v1"]
    sockets = []
    # 取り込んだ子ノードをそのまま使う（位置は PCB_v1 の中の座標 = 基板の下面 z 0 のまま）。
    # ソリッドを包み直すと 47 個分の形が別々に書き出されて STEP が 80MB になるので、包み直さない。
    sockets = [c for c in old_pcb.children if c.label.startswith(SOCKET_LABEL)]
    print(f"ソケット: {len(sockets)} 個を追加")

# --- 書き出し ---
parts = list(others)                      # 部品も子ノードのまま（同じ形の部品を 1 回だけ書き出すため）
assy = Compound(label="ACUITY47", children=[new_board] + parts + sockets)
export_step(assy, TARGET)

# --- 確認 ---
assert abs(new_board.bounding_box().min.Z) < 1e-3 and abs(new_board.bounding_box().max.Z - BOARD_THICKNESS) < 1e-3
chk = import_step(TARGET)
b = Compound([c for c in chk.children if c.label == BOARD_LABEL][0].solids()).bounding_box()
n_sock = sum(1 for c in chk.children if c.label.startswith(SOCKET_LABEL))
allb = chk.bounding_box()
print(f"書き出し: {TARGET.relative_to(ROOT)}")
print(f"  基板 z {b.min.Z:.3f}〜{b.max.Z:.3f}, 外形 {b.size.X:.2f} × {b.size.Y:.2f}")
print(f"  部品 {len(chk.children)} 個（うちソケット {n_sock}）, 全体 z {allb.min.Z:.3f}〜{allb.max.Z:.3f}")
