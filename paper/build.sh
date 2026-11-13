#!/bin/bash
# Rebuild everything: dataset (needs ROS sourced and the robot copies) -> numbers -> figures -> PDF.  ./build.sh [--no-data]
set -e
cd "$(dirname "$0")"
if [ "$1" != "--no-data" ]; then python3 scripts/build_dataset.py; fi
python3 scripts/make_numbers.py
for f in scripts/fig*.py; do python3 "$f"; done
cd tex && pdflatex -interaction=nonstopmode main.tex > /dev/null && bibtex main > /dev/null && pdflatex -interaction=nonstopmode main.tex > /dev/null && pdflatex -interaction=nonstopmode main.tex | tail -2
cp main.pdf ../main.pdf
ls -la "$(cd .. && pwd)/main.pdf"
