#!/usr/bin/env python3
"""Generate secrets.h (gitignored) for a sketch from ../network.json."""
import json, pathlib, sys
root = pathlib.Path(__file__).resolve().parent.parent
cfg = json.loads((root / "network.json").read_text())
esc = lambda s: s.replace("\\", "\\\\").replace('"', '\\"')
for sketch in sys.argv[1:]:
    p = root / "firmware" / sketch / "secrets.h"
    p.write_text(f'#pragma once\n#define HOME_SSID "{esc(cfg["SSID"])}"\n#define HOME_PASS "{esc(cfg["Password"])}"\n')
    print("wrote", p)
