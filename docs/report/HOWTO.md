# Report: how to edit and rebuild

Sources: `report_en.md` (main, English), `ozet_tr.md` (Turkish summary). Output: `build/` (docx + pdf).

    docs/report/build.sh              # documents only
    docs/report/build.sh --figures    # also regenerate figures/ (data plots, result copies, diagrams)
    docs/report/build.sh --simulink   # also re-export the Simulink images from MATLAB (slow)

## Add a section
Write a Markdown heading (`#`, `##`) in `report_en.md`; numbering and the table of contents are automatic. `{-}` after a heading
leaves it unnumbered. Mark status in the text: [measured], [preliminary], [not validated].

## Add a figure
* Screenshot (window only, Alt+PrtSc -> ~/Pictures/Screenshots):
  `docs/report/add_figure.sh latest <name> "<caption>"` (or a file path instead of `latest`). It copies, compresses (< 480 KB),
  registers the caption in `figures/CAPTIONS.md` and prints the line to paste, e.g.
  `![Caption](figures/20261028_name.png){#fig:name width=95%}`.
* Refer to it as `@fig:name` (becomes "Figure n"); tables: wrap in `::: {#tbl:name}` ... `:::` with a `Table: caption` line and
  refer to `@tbl:name`. Sections: `## Heading {#sec:name}`, refer to `@sec:name` (becomes "section n.m").
* Plots from repo data: add a function to `tools/make_figures.py`; result plots from other folders: add to `COPIES` there.

## Add or change a diagram
Edit the source in `diagrams/` (Graphviz `.dot`, or `.py` for matplotlib-based ones), register a new one in `DOT` / `PY` in
`tools/make_figures.py`, then `build.sh --figures`. `control_block.dot`, `software_robot.dot` and `software_pc.dot` are hand-placed for a portrait page: render with `neato -n2`, and keep
fontsize x (page text width / native width) >= 8 pt.
Never edit the PNGs in `figures/diag_*`; they are generated (the PDF build uses the vector `.pdf` next to them).
