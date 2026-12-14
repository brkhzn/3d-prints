# 3D prints

My custom 3D-printable models. Each folder has the STL, a preview, and the Python script that generates it.

| Print | Grid | Size (mm) | Time / PLA* | Status |
|---|---|---|---|---|
| [Anker charger cradle](gridfinity/anker-charger-cradle) | 3×2 | 125.5 × 83.5 × 23 | 1h 10m / 39 g | Printed, fits |
| [Hisense soundbar remote holder](gridfinity/hisense-remote-holders) | 4×1 | 167.5 × 41.5 × 30 | 1h 25m / 58 g | Not printed yet |
| [Hisense projector remote holder](gridfinity/hisense-remote-holders) | 5×1 | 209.5 × 41.5 × 30 | 1h 40m / 68 g | Not printed yet |

\*Bambu Lab A1, 0.4 mm nozzle, 0.20 mm Standard profile. No supports needed.

## Changing a model

Sizes and clearances are at the top of each script. Edit them, then run:

```
pip install -r requirements.txt
python gridfinity/anker-charger-cradle/anker_cradle.py
```

The script writes the STL into its own folder.
