# LamaRRacing project site

Local website for the LamaRRacing Roboracer (F1TENTH) final project, Uni Bonn Racing Lab, winter term 2026/27.
Plain HTML, CSS and JavaScript: no build step and no external scripts. Online it loads two Google fonts
(Inter, Space Grotesk); offline it uses the system font and everything else works the same.

## Run it

```bash
cd Roboracer_learning_website
python3 -m http.server 8000 --bind 127.0.0.1   # keep this terminal open while you browse
```

Then open http://localhost:8000 in a browser; stop the server with Ctrl-C.
Without a server, `xdg-open index.html` (Linux) or `open index.html` (macOS) also works.

## Pages

| Page | Content |
|---|---|
| `index.html` | overview: the pipeline, who builds what, timeline, state of 31 December |
| `report.html`, `report.pdf` | **December report**: everything that was built, how it works, formulas, charts, videos, all results, limits |
| `plan.html` | the plan of 15 December, with a table of what became of it |
| `tasks.html` | Deniston's 22 tasks and their state |
| `run.html` | all commands: laptop, first day at the track, day before a race, troubleshooting |
| `week1.html` | the first version of the `real_car` package (16 December) |

Light and dark theme: the button in the top bar, otherwise the system setting.

## Files

| Files | Content |
|---|---|
| `data/report-data.js`, `media/dec_*` | charts, videos and pictures of the December report. They come from simulator runs of 31 December 2026 |
| `data/site-data.js`, the other `media/` | the same for `week1.html`, simulator runs of 16 December 2026 |
| `assets/site.js` | theme button, line and column charts, tooltips |
| `assets/report.js` | the other charts and the diagrams |

`report.html` is made by a script from result files (the scripts are described at the end of the report), so change the
script and not the page. The PDF is the page printed with `report.html?print`.
