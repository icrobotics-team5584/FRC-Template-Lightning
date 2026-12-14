"""Create Bessie's red bumper variant from an installed blue mesh."""
from pathlib import Path
import json
import os
import shutil
import struct

root = Path(os.environ["APPDATA"]) / "AdvantageScope/userAssets"
source = root / "Robot_Bessie2026"
target = root / "Robot_Bessie2026Red"
target.mkdir(exist_ok=True)
for original in source.iterdir():
    if original.suffix != ".glb":
        shutil.copy2(original, target / original.name)
        continue
    data = original.read_bytes()
    length = struct.unpack_from("<I", data, 12)[0]
    model = json.loads(data[20:20 + length])
    if original.name == "model.glb":
        bumper = model["materials"][0]["pbrMetallicRoughness"]
        assert bumper["baseColorFactor"] == [0.0, 0.2, 0.8980392156862745, 1.0]
        bumper["baseColorFactor"] = [0.85, 0.025, 0.025, 1]
    metadata = json.dumps(model, separators=(",", ":")).encode()
    metadata += b" " * (-len(metadata) % 4)
    remainder = data[20 + length:]
    header = struct.pack("<4sIII4s", b"glTF", 2, 20 + len(metadata) + len(remainder), len(metadata), b"JSON")
    (target / original.name).write_bytes(header + metadata + remainder)
config = json.loads((target / "config.json").read_text())
config["name"] = "Bessie 2026 Red (5584)"
(target / "config.json").write_text(json.dumps(config, indent=2))
