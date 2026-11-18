#!/bin/bash
# Rebuild everything: dataset (needs ROS sourced and the robot copies) -> numbers -> figures -> PDF.  ./build.sh [--no-data]
set -e
cd "$(dirname "$0")"
if [ "$1" != "--no-data" ]; then python3 scripts/build_dataset.py; python3 scripts/yaw_openloop.py; fi
python3 scripts/make_numbers.py
python3 scripts/make_tables.py
python3 scripts/make_letters.py
for f in scripts/fig*.py; do python3 "$f"; done
cd tex && pdflatex -interaction=nonstopmode main.tex > /dev/null && bibtex main > /dev/null && pdflatex -interaction=nonstopmode main.tex > /dev/null && pdflatex -interaction=nonstopmode main.tex | tail -2
cp main.pdf ../main.pdf
# reading copy without line numbers (same bibliography)
cp main.bbl main_clean.bbl && for i in 1 2; do pdflatex -interaction=nonstopmode -jobname=main_clean '\def\cleanversion{1}\input{main}' > /dev/null; done
cp main_clean.pdf ../main_clean.pdf
# supplementary tables S1 (runs) and S2 (box hits), from the same generated table files
for i in 1 2; do pdflatex -interaction=nonstopmode supplementary.tex > /dev/null; done
cp supplementary.pdf ../supplementary.pdf
ls -la "$(cd .. && pwd)/main.pdf"
