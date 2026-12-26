set -e
R="uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python"
$R cad.py > out/log_cad.txt 2>&1; $R check.py towers > out/log_towers.txt 2>&1; $R check.py clash > out/log_clash.txt 2>&1
$R check.py swing > out/log_swing.txt 2>&1; $R check.py swing -1 > out/log_swing_palm.txt 2>&1; $R check.py asm > out/log_asm.txt 2>&1; $R check.py png > out/log_png.txt 2>&1
