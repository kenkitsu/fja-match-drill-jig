# FJA match-drill jig: project context

Concept design of a match-drilling jig for a tang-and-clevis Frangible Joint Assembly (FJA) used on a payload fairing (PLF). The jig drills the pin holes that join the two extruded FJA members, which are then fitted with interference Hi-Lite pins and collars. This file carries the decisions from the design chat so work can continue here.

## Files
- `params.json`: every dimension. Edit values here, never hard-code them in `build.py`.
- `build.py`: CadQuery model of all parts. Writes `viewer/model.json` (meshes for the viewer) and STEP files to `viewer/step/`.
- `viewer/index.html`: three.js viewer with a Model tab (assembly, length/radius/explode/drill-hole sliders, section, PLF fit check, solo part view with STEP download) and a Notes tab (all explanation text, section drawing, station recipe calculator, rules, open questions). Keep explanations in the Notes tab only; the Model tab stays free of prose.
- `serve.py`: serves the viewer on localhost with caching off.
- `reference/`: the user's drawing, sketches and EBAD photos that the geometry is based on.

## Commands
- `python build.py`: fast (about 5 s). Meshes for the viewer, 100 mm segment STEPs and jig part STEPs.
- `python build.py --only clevis,tang`: export STEP only for those parts; viewer meshes always refresh.
- `python build.py --variants segment,straight,arcs --assy`: full release set (slow, about 80 MB of STEP).
- `python build.py --list`: part ids.
- `python serve.py`: open the viewer at http://localhost:8000.
- Workflow: change `params.json` or `build.py`, run the fast build, reload the browser. Build arcs and assemblies only when the user asks for a release.

## Coordinates and conventions
- Units mm. X along the part, Y through the clevis (hole axis; the ring centre is on +Y), Z vertical with Z = 0 at the bottom of the tang member and Z = 127 (5.00 in) at the top of the clevis member.
- Section values in `params.json` are inches: `t_*` measured down from the top of the 5.00 in profile, `half_w_*` from the centre plane.
- Colours: clevis member green `#3cc93c`, tang member blue `#3fb6f0`, Hi-Lite pins and collars pink/magenta, jig steel grey, drill module orange.
- FJA members are built from a 100 mm repeat segment. Hi-Lite holes at x = 12.5 + 25k, PLF interface holes at x = 25 + 50k. Interface stations sit at multiples of 50 mm so their pins (s ± 25) land in interface holes. The viewer mirrors these rules in `layout()`; keep both in sync.
- Curvature is in plane (easy-way bending, about Z). For radius R the viewer places rigid parts by rotating about (0, R, 0) by s/R; STEP arcs are revolves about the same axis.

## Geometry as agreed with the user
- Clevis member (green), upper: PLF clevis on top (0.95 in slot, 5x the original 0.19 in, for a 0.94 in PLF blade; 0.10 in flanges, 1.15 in wide overall; interface-hole row 0.45 in from the top), solid neck, shoulders flaring to 0.66 in, legs with an open slot (0.32 in wide) reaching up to 1.86 in. The slot above the tang is the expanding-tube cavity; V-notches on the outer walls at mid-cavity (placeholder).
- Tang member (blue), lower: tang top at 2.68 in, fills the slot, necks below the legs, PLF clevis at the bottom (mirror of the top one, same widened slot).
- Pins: low in the legs at 3.18 in, through leg, tang, leg. Hole axis radial.
- Inert tube dummy in the cavity with clearance all round (no preload). No ordnance ever in the jig.
- PLF frames (upper and lower) are reference parts for a fit check only; the jig assemblies exclude them.

## Jig design rules (do not break these)
1. The jig locates the FJA only through the PLF clevis interfaces, using tooling tangs that copy the PLF blade (same thickness, depth and hole pattern), pinned through the flight holes. Slip-fit pins, no clamping across the clevis flanges, 2 mm air gap between the tang holders and the clevis tips, 1.4 mm clearance at the slot bases.
2. The upper (datum) tooling tang is rigid. The lower (float) tooling tang rides a Z-slide and locks only at zero load, so the 2.40* stack is set without axial force through the notch walls.
3. Notch band (cavity walls, between slot top and tang top) is a keep-out: no jig contact, at least 2 mm clearance.
4. Drill thrust closes in a loop: drill, sled bushing, leg, tang, leg, coaxial anvil with exit bushing, C-bridge, back to the sled. All contact is in the lug band around the pins.
5. The drill sled touches the clevis with two pads spaced along the arc, so the drill axis is radial at any radius. One module serves straight and all radii.
6. Radius range 2.7 m to 20 m plus straight, lengths 0.4 m to 7.5 m straight. One fixed bench for every job (8.0 × 1.32 m: 4 ground plates on one welded frame, keyed, bolted and ground as one surface; never rearranged with part length). Adjustable interface stations on it are set from a computed recipe (Notes tab), rather than fixed curved beds (hundreds would be needed). Stations follow the part's free shape, never force it. Curved setups beyond the grid, slide strokes or ±45° yaw are flagged red in the viewer.
7. Holes within 75 mm of a station are skipped by the module slider (clash with the station); drilled after releasing that station.
8. The drill module takes its datums from the extrusion, never from the bench: Y from two sled pads on the clevis leg face (midway between holes, `module.sled_pad_x_mm`), Z from three hardened ledge points under the clevis leg bottom edges: two on a removable insert under the sled (near leg) and one on a removable insert on the C-bridge foot (far leg), so seating is kinematic and roll is controlled (sets the hole edge distance directly; balancer lifts the module to seat them), X from a diamond index pin (flats top and bottom, free in Z) in the nearest PLF interface (flight) hole. The viewer Datums toggle shows all three. A pitch slide on the C-bridge sets each hole's offset from that flight hole (stroke ±30 mm), so pitch is adjustable and errors never accumulate. Viewer kind `index` places the index head and pin at the nearest flight hole.
9. Bench top: 7 T-slots along X (DIN 650 size 18, y = -300..900 step 200) clamp only; hardened Ø16 bushings on a 50 mm X grid in rows A-F (y = -200..800 step 200) locate. The bench is shifted +25 mm in X (`bench.x0`) so no bushing falls on a plate joint. Each station is one stack, every joint pinned, railed or pivoted and then clamped (nothing floats): foot (round + diamond pin in two bushings 400 mm apart in Y, then 4 M12 T-bolts) → X slide (profile rails, 1 mm screw, glass scale, ±25 mm) → Y slide (same, ±100 mm) → yaw turntable Ø220 on a Ø30 pivot spigot under the FJA centre plane (worm drive, degree scale, 4 clamp bolts in arc slots, ±45°) → column and Z-rail flanges dowelled and bolted to the turntable. The part centre sits at the bench origin; a station at arc position s stands at X = R sin(s/R), Y = R(1 - cos s/R), yaw = s/R, split into grid hole + slide offsets by `station_set()` / `stationSet()` (keep both in sync). Viewer kinds: `bench` and `frame` fixed, `foot` at the grid hole, `xslide` at (X, row), `yslide` at (X, Y), all unrotated; `station` and up rotate with the part. End stations sit at ±floor((L/2 - 50)/50)·50, at least 2 stations.

## Placeholders still to confirm with the user
Notch shape and ligament; Hi-Lite pitch (25 mm), pin size (3/16 in) and interference; PLF blade thickness, clevis slot width and depth, interface-hole pattern and pin size; section dimensions measured from sketches (slot width 0.32 in, slot top 1.86 in, tang top 2.68 in, leg bottom 3.67 in, pin 3.18 in); alloy and temper; longest curved part and whether large radii are true arcs or conical sections; drilling equipment; tolerances; production rate.

## Notes for working here
- The viewer loads three.js 0.160.0 from cdn.jsdelivr.net and JSZip from cdnjs; it needs internet the first time.
- Downloads in the viewer use a plain browser download locally (the `claude.use("downloads")` path is only for the hosted artifact). STEP files are fetched from `step/<name>`, with `step/<name>.txt` as the hosted fallback.
- Before claiming a geometry change works, rebuild and check for clashes, for example by intersecting STEP solids (see the clash-check snippet in README.md).
