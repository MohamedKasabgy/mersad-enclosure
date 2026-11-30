# MERSAD V2 CAD source

Units are millimetres. The delivered outer plastic envelope is 76 × 46 × 32.2 mm. Power-lead bend space is outside that envelope.

`build_v2.py` is the editable native Manifold3D geometry source. `parameters.json` holds board/reference envelopes and case parameters; mounting, terminal fanout and retention coordinates are also explicit in the builder. Changing an envelope alone does not automatically redesign every mount: update the corresponding geometry and rerun the checks. This is an engineering prototype, not a claim of measured physical fit.

The generated `MersadCustomV2.scad` contains native union/difference geometry for each named part, with no imported STL dependency. Select the `part` variable. OpenSCAD was unavailable in this environment; its CSG was generated from the same primitive operations, while delivered STL checks used Manifold3D. STL print orientations differ from assembly coordinates: lid and upper cable clamp are flipped flat-face-down.

Reproduce in a fresh Python 3.12 environment:

```
python -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python render_final.py
```

`render_final.py` runs `check_assembly.py`, which builds all meshes, fails if a part is not a single watertight solid, checks nominal assembly including factory headers, fastener cores, boards, component allowances, wire routes and antenna regions, then renders final z-buffer images. It also validates the alternative reference-size IMU shoe. Run this command last: the basic builder writes simpler diagnostic previews before the final renderer replaces them.

Use ONE IMU shoe. The actual ASIN seller says 38×36mm but the scale/pitch conflicts with that claim; the alternative 25.4×22.86mm shoe is explicitly the original/reference footprint, not a verified dimension of the user's clone. Corner clamps and hard datums retain each profile. The low-profile solder harness and dry assembly are part of the compact build. No taller-clearance profile is included.

The factory ESP header plastic is retained and supported by the rails. Trim only excessive protruding solder tails to the modeled maximum of 3mm below PCB; inspect every joint. The GPS Qwiic cable uses LEFT J2 in this geometry; the other connector is electrically parallel but lies near the reserved ANT area. Keep GPS through-hole rows empty. IMU tall upright headers and Dupont housings are outside the 5mm component budget and must be replaced by low-profile insulated soldered leads for this compact build.

GPS frame: its four post bases sit0.8mm below the main frame. Use build-plate support beneath the raised bars/ears, remove support fully and pre-tap the M2 pilots before electronics are installed. Do not force screws through a PCB. PETG prototype,0.4mm nozzle,0.2mm layers,4perimeters,35%infill; preview small lips/bridges in your slicer. The 0.6mm distribution cover uses3solid0.2mm layers.

No physical printing, fit, RF, thermal, vibration, crash, weatherproof or automotive electrical qualification was performed. Nominal modeled clearance is evidence about the source geometry only. Electrical terminal mapping is authoritative in `harness.csv` and `internal-harness-v2.json`; representative 3D wire endpoints are route corridors, not exact terminal coordinates.
