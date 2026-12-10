# Drone Viewer

Procedural Blender model of a fixed-wing LiDAR / photogrammetry survey drone, including its internal construction, plus a web viewer.

**Live viewer:** https://pe3u.github.io/drone-viewer/ (the `web/` folder, deployed by `.github/workflows/pages.yml` on every push to `main` that touches it).

## Model (Blender 5.2, metres, nose toward -X)

Built entirely by the Python scripts in `scripts/`. Edit them, not the `.blend`.

| Script | Builds |
|---|---|
| `dl.py` | Library: flat-colour palette, part builder (boxes, cylinders, lathes, lofts, tubes), fuselage profile, NACA airfoils, `DETAIL` tessellation factor |
| `fuselage.py` | Shell, removable side panels and top hatch (with fasteners), bulkheads, floor, aft tray, longerons, wing joiner tubes, belly skids |
| `wings.py` | Wing skins with winglets, flaps, ailerons, ribs, spars, servos, pushrods, nav lights, pitot probe |
| `tail.py` | Horizontal stabilisers, elevators, vertical fin, rudder, ventral fin |
| `fillets.py` | Root fairings blending the wing, tailplane, fin and ventral fin into the fuselage (quarter-ellipse plan curves, pressed onto the hull) |
| `propulsion.py` | Motor mount, outrunner motor, spinner, 2-blade pusher prop |
| `payload.py` | LiDAR, gimballed mapping camera, GNSS antenna, datalink antenna |
| `avionics.py` | IMU, flight controller, data processing unit, battery, PDB, ESC, tail servos, radio, GNSS receiver, auxiliary electronics |
| `interior.py` | Packed interior: hull-conforming modules per bay (payload computer, storage, satcom, fan, BMS, parachute, payload and belly batteries, Remote ID / ADS-B, tail equipment). `conform()` builds a block = rect ∩ hull − keep-outs |
| `wiring.py` | Harness: power, motor phases, data, servo looms, RF coax, cable ties, routed along the floor, the G1 tray and the risers |
| `fill_check.py` | Voxel measure of the interior fill (and `overlaps()` for part collisions) |

Interior fill: **61.4 % (HD) / 61.3 % (Lite)** of the 53 L fuselage interior, measured by `fill_check.py` and stored on the root node (`fill` extra), shown in the viewer stats.

Every part is a closed mesh (so section cuts can be capped) and carries metadata (label, group, explode vector, description) exported as glTF extras.

## Pipeline

1. In Blender (MCP or the Text editor): run `scripts/rebuild_export.py`. It rebuilds the model and writes `web/drone_lite.glb` (DETAIL 0.5, ~46k tris) and `web/drone.glb` (DETAIL 1.0, ~112k tris), Draco-compressed, then saves `survey_drone.blend`.
2. Local viewer: `node web/serve.js`, then open http://127.0.0.1:8370/.
3. Single-file page for the claude.ai Artifact host: run `rebuild_export.py` with `OUTDIR=artifact/raw` and `COMP="none"`, then `node scripts/build_artifact.js` → `artifact/survey-drone.html`.

## Viewer

three.js 0.170: orbit / auto-orbit, autoplay guided tour (17 steps), collision-free exploded view (the fuselage shell, root fairings and frame open like a clam, and the parts leave in waves along paths planned so that nothing passes through anything else; the background blurs while exploded), Solid / Cutaway / X-ray / Off skins, section planes (side, station, plan) with stencil caps and sweep, labels fixed on a ring around the drone with faint leader lines (orbiting moves only the lines), label, arrow and title colours that turn bright or dark to suit the background, part list with hide / isolate / focus, control-surface check, motor run, wireframe, HD / Lite LOD switch, light and dark themes. Every surface is a near-black, mostly matte physical material: carbon twill, brushed metal, moulded plastic grain and fabric with a faint satin sheen, and glass and lenses that refract. The ground 100 m below the drone is made of real aerial photographs of glaciers and ridges in Heer Land, Svalbard, shown at 1:8 in three nested 4096 px levels (0.7, 2.2 and 10.5 m of terrain per pixel), so it stays sharp from straight below out to the rim, where it eases out by viewing angle to nothing. The dark theme adds stars and an aurora borealis in broken curtains around the horizon and overhead. Auto-orbit takes ten minutes per turn. The controls are one dock at the bottom, the same on phones and desktops: play, the exploded-view slider and three tabs (View, Inside, Parts) that open one sheet at a time; wider windows also show the camera buttons in it. Selecting a part opens a description card that finds the free spot nearest the part without covering it. Keys: Space play/pause, E explode, Esc deselect. `?lod=lite` forces the light model.

## Credits

Ground imagery: © [Norwegian Polar Institute](https://www.npolar.no/), orthophotos of Svalbard 2008-2012 (service `NP_Ortofoto_Svalbard_Historisk_2008_2012_WMTS_25833`), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) under the [terms of use](https://geodata.npolar.no/bruksvilkar); cropped, resampled and recompressed with `scripts/sat_tool.js` (`mosaic()` centred on UTM 33N 557000, 8634000; 2880, 9200 and 43200 m squares). Do not swap in the current service `NP_Ortofoto_Svalbard_WMTS_25833`: that one is non-commercial. The exploded-view paths are planned by `scripts/plan_explode.js`, which writes them into `web/app.js`; rerun it after the model changes.
