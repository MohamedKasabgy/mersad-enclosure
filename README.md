# MERSAD enclosure V2

علبة تثبيت للـESP32 وBNO085 وSparkFunNEO-M9N، مع أسلاك قصيرة داخلية.

**76 × 46 × 32.2 mm**, 37.4% less external volume than V1. This is a reference-derived printing prototype; actual fit, RF, heat and vibration remain untested.

- [Send this ZIP to the print shop](deliverables/MERSAD_For_Print_Shop.zip)
- [Download all five design images](deliverables/MERSAD_Enclosure_Images.zip)
- [Complete engineering CAD/STL package](deliverables/MERSAD_Custom_Enclosure_V2.zip)
- [Arabic assembly and wiring guide](READ_ME_FIRST_AR.html)
- [Parts and screws](BOM.csv), [wiring table](harness.csv)

![Component arrangement](preview/assembled-cutaway.png)

## Printing

The shop handoff contains 13 STL files: 10 common parts, two alternative IMU shoes and one ESP fit coupon. Print one of each; the final assembly uses **one IMU shoe only**, 11 printed parts total. The optional 1mm spacer in the complete source is excluded from the print-shop pack. Units are millimetres and scale is 100%. The lid and upper cable clamp are already oriented for printing; the GPS frame needs build-plate supports as described in the guide.

The actual IMU seller drawing states38×36mm but conflicts with its image proportions; the alternative25.4×22.86 shoe is a reference, not a claim about the user's clone. Tall headers/Dupont housings do not fit the compact direct-wired height allowance.

## Power and assembly

Use one regulated **USB5V** source. The captured power lead connects to the labelled ESP5V/VIN andGND. Never use raw vehicle12V, and disconnect the main lead before connecting MicroUSB for service. Use the guide's LEFT GPS Qwiic J2 socket and the existing firmware GPIO assignments. Assembly calls for22nylon M2screws and13nuts, short insulated wire and an M2tap; the hardware list is authoritative.

## Editable source and checks

`parameters.json`, `build_v2.py`, `MersadCustomV2.scad`, `check_assembly.py`, and `render_final.py` are included. Run the builder, checker and final renderer in that order after installing `requirements.txt`; rendering was authored on macOS with local Arial. OpenSCADCSG is provided, but its own compiler was not run for this release.

All14STL solids are closed, positive-volume, single-component meshes. Nominal PCB, clamp, fastener, header, wire and active-antenna checks passed; the larger ESP RF-margin exception is documented. These digital checks do not certify a physical printed assembly.

Related: [ESP32 firmware](https://github.com/MohamedKasabgy/mersad-firmware) · [Project index](https://github.com/MohamedKasabgy/mersad-project)
