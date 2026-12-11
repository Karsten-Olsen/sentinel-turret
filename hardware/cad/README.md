# Mechanical CAD & 3D-Printed Parts (`sentinel-turret`)

Organizes mechanical source files, printable meshes (Bambu Lab P1S/A1), and third-party sensor reference CAD for the pan-tilt vision + RPLIDAR A1 rig.

## Folder Structure
- `src/` — Editable native CAD & neutral exchange files (`.SLDPRT`, `.SLDASM`, `.f3d`, `.step`)
- `stl/` — Exported print-ready meshes (`.stl`, `.3mf`)
- `reference/` — Downloaded component reference models (e.g. GrabCAD RPLIDAR A1, MG90S, Pi 5) — *keep files >10 MB out of Git per `AGENTS.md` Rule 5*

## Print & Fit Notes
- **Recommended settings:** PLA+ or PETG, `0.20 mm` layer height, `3–4` wall loops, `20%` gyroid infill.
- **M2.5 clearance holes (RPLIDAR A1 / Pi 5):** `2.8–2.9 mm` diameter for clean slip-fit with M2.5 nylon standoffs/screws.
- **RPLIDAR screw depth safety:** Never thread >`3–4 mm` into the RPLIDAR A1 bottom bosses (use a nylon washer if stud is `6 mm`).
- **Sensor fusion (`EXP-004`):** Keep the pan-tilt mount either cleanly above or outside the RPLIDAR's horizontal 360° scan plane, and balance the C922 CG over the tilt axis to stay within MG90S torque limits.
