#!/usr/bin/env bash
# Add an image (e.g. a window screenshot taken with Alt+PrtSc, saved in ~/Pictures/Screenshots) to the report figures.
#
#   docs/report/add_figure.sh <image> <name> "<caption>"
#   docs/report/add_figure.sh ~/Pictures/Screenshots/"Screenshot from 2026-10-28 16-35-16.png" console_g2c "Station-keeping console during ..."
#   docs/report/add_figure.sh latest <name> "<caption>"          # 'latest' = newest file in ~/Pictures/Screenshots
#
# Copies it to figures/<YYYYMMDD>_<name>.png (date = the image's modification date), compressed (< 480 KB, <= 1800 px wide),
# registers the caption in figures/CAPTIONS.md and prints the Markdown line to paste into report_en.md / ozet_tr.md.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
if [ $# -ne 3 ]; then
  sed -n '2,10p' "$0"; exit 2
fi
src="$1"; name="$2"; caption="$3"
if [ "$src" = latest ]; then
  src="$(ls -t "$HOME"/Pictures/Screenshots/* 2>/dev/null | head -1 || true)"
  [ -n "$src" ] || { echo "no screenshot in ~/Pictures/Screenshots"; exit 1; }
fi
[ -f "$src" ] || { echo "not a file: $src"; exit 1; }
[[ "$name" =~ ^[a-z0-9_]+$ ]] || { echo "name: lower case letters, digits and _ only"; exit 1; }
date="$(date -r "$src" +%Y%m%d)"
out="figures/${date}_${name}.png"
python3 "$here/tools/compress_png.py" "$src" "$here/$out"
reg="$here/figures/CAPTIONS.md"
[ -f "$reg" ] || printf '# Figure register (add_figure.sh)\n\n| file | label | caption | source |\n|---|---|---|---|\n' > "$reg"
grep -q "| $out |" "$reg" && sed -i "\#| $out |#d" "$reg"
printf '| %s | fig:%s | %s | %s |\n' "$out" "$name" "${caption//|/\\|}" "$(basename "$src")" >> "$reg"
echo
echo "Paste into the report (and refer to it as @fig:$name):"
echo
echo "![${caption}](${out}){#fig:${name} width=95%}"
