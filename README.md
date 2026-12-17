# FJA match-drill jig (concept)

Parametric CadQuery model and 3D viewer of a match-drilling jig for a tang-and-clevis Frangible Joint Assembly with PLF clevis interfaces. Straight parts up to 7.5 m and radii from 2.7 m to 20 m.

## Setup
1. Python 3.10 or newer.
2. `pip install -r requirements.txt` (installs CadQuery, about 300 MB).
3. `python build.py` to refresh the viewer meshes and quick STEP files.
4. `python serve.py` to open the viewer at http://localhost:8000.

The full STEP set for the current parameters is already in `viewer/step/`.

## Continue with Claude Code
Open a terminal in this folder and start Claude Code (setup: https://docs.claude.com (Claude Code section)). It reads `CLAUDE.md` automatically, which holds the design rules and history. Good first prompts:
- "Read CLAUDE.md and params.json, then run the fast build and open the viewer."
- "Change the PLF slot to 0.20 in, rebuild clevis and tang, and check for clashes."
- "Build the full release set."

## Everyday commands
| Task | Command |
|---|---|
| Fast rebuild (viewer + segments + jig parts) | `python build.py` |
| Rebuild STEP for some parts only | `python build.py --only clevis,tang` |
| Long and curved member STEPs | `python build.py --only clevis,tang --variants segment,straight,arcs` |
| Full release incl. assemblies | `python build.py --variants segment,straight,arcs --assy` |
| List part ids | `python build.py --list` |
| Viewer | `python serve.py` |

## Clash check
```python
import cadquery as cq
I = lambda f: cq.importers.importStep("viewer/step/" + f)
a, b = I("clevis_segment_100mm.step"), I("tang_segment_100mm.step")
print(sum(s.Volume() for s in a.intersect(b).solids().vals()))   # 0 = no overlap
```

## Folder
- `params.json`: all dimensions
- `build.py`: CAD
- `viewer/`: index.html, model.json, step/
- `reference/`: drawings, sketches and photos the geometry follows
- `CLAUDE.md`: context for Claude Code
