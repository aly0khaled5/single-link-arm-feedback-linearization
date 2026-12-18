# Final report (Team 23)

- `Team23_Final_Report.pdf` – the report (IEEE conference format, 9 pages).
- `Team23_Final_Report.tex` + `figs/` – LaTeX source (IEEEtran). To edit on Overleaf, upload the .tex file and the `figs` folder.
- `make_figures.py` – regenerates every figure in `figs/` and `data/metrics.txt` from the logs in `data/`.
- `data/hw_*.csv` – hardware logs (2026-12-15/16); `data/sim_*.csv` – the same scripts run with `armctl --sim`.

Rebuild locally (WSL, TeX Live with the `texlive-publishers` package):

    python make_figures.py
    pdflatex Team23_Final_Report.tex && pdflatex Team23_Final_Report.tex
