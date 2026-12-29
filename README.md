# gvi-cad
cad for the gvi project. codex generates the stl file required for 3d printing

## Generate the four printable parts

From the checkout root in the cloud (Python 3.12.14 and CadQuery 2.7.0 were already installed), run

```sh
XDG_CACHE_HOME=/tmp/gvi-cache python generate.py
```

For a fresh local Linux/macOS environment use

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install cadquery==2.7.0 cadquery-ocp==7.8.1.1.post1 numpy==2.3.5
python generate.py
```

Edit the constants at the top of `generate.py` and rerun with assertions enabled.
Import the binary files in `output_stl/` as **millimeters**. Each pair shares assembly coordinates.
The script checks single valid CAD solids, seated interference, sampled lid angles and equipment envelopes.
It reads back each STL, reports triangles and bounds, and checks winding, nonzero triangle area and closed manifold vertex rings.

- The case is centered on XY with its outside bottom at Z=0. The hinge and latch hardware extends beyond the specified shell and plate. Press the pins down into the rear sockets and flex both front hooks outward to release.
- The packing check assumes the 150 × 72 bank is centered at (0, −28.4) on a separate 7.2 mm pad, clearing the post bases. Trim the pad around the posts. The hub sits at (38, 37). Verify actual board hole positions and connector space before printing. The requested rectangular pitch is used directly.
- View the glasses from behind with +Y up and +X on the wearer's right. The fixed temples measure 145 mm along the centerline. Feed the cable from the right tip through the side exit and matching cover notch. Press the two hooks into the upper and lower grooves. The camera has 6.5 mm clear depth beneath the seated cover.
- Test snap fits in a resilient filament such as PETG before committing to a full print. Keep supports out of the wire bore. The solid faceplates obstruct vision. Verify fit and safety off the wearer before use.
