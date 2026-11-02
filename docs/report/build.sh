#!/usr/bin/env bash
# Builds the report: build/report_en.{docx,pdf} and build/ozet_tr.{docx,pdf} from the Markdown sources.
#
#   docs/report/build.sh              documents only (uses the figures as they are in figures/)
#   docs/report/build.sh --figures    also regenerate figures/ from the repos and diagrams/ (tools/make_figures.py)
#   docs/report/build.sh --simulink   also re-export the Simulink model images from MATLAB first (slow), then --figures
#
# Needs: pandoc (3.x), xelatex (texlive-xetex, texlive-latex-recommended/extra, texlive-fonts-recommended, lmodern),
# DejaVu fonts, graphviz (dot/neato) and python3 with matplotlib + Pillow for --figures, MATLAB for --simulink.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here"
case "${1:-}" in
  --simulink) (cd ../.. && matlab -batch "run('docs/report/diagrams/export_simulink.m')"); python3 tools/make_figures.py ;;
  --figures)  python3 tools/make_figures.py ;;
  "") ;;
  *) sed -n '2,8p' "$0"; exit 2 ;;
esac
mkdir -p build
common=(--toc --toc-depth=2 --number-sections --resource-path=. --lua-filter=tools/crossref.lua)
latex=(--pdf-engine=xelatex --lua-filter=tools/vector.lua -H tools/header.tex
       -V mainfont="DejaVu Serif" -V sansfont="DejaVu Sans" -V monofont="DejaVu Sans Mono" -V mathfont="DejaVu Math TeX Gyre"
       -V geometry:margin=2.2cm -V fontsize=10pt -V colorlinks=true -V linkcolor=black -V urlcolor=blue -V papersize=a4)
for doc in report_en ozet_tr; do
  pandoc "$doc.md" -o "build/$doc.docx" "${common[@]}" --lua-filter=tools/vector.lua --reference-doc=tools/reference.docx   # A4, 1.8 cm margins: full-page figures keep >= 8 pt
  pandoc "$doc.md" -o "build/$doc.pdf" "${common[@]}" "${latex[@]}"
  echo "built build/$doc.docx build/$doc.pdf"
done
ls -la build/*.docx build/*.pdf
