"""Pack the Husky STL meshes into one small JSON file for the page (base64, so any static host serves it).

Usage: python3 mesh.py <folder with the STL files> <out.json>
Data: int16 triangle corners, x y z, 9 values per triangle, "scale" units per metre. parts: name -> [first corner, corner count].
"""
import base64, json, struct, sys, pathlib
import numpy as np
SCALE = 20000  # int16 units per metre, so +-1.6 m at 0.05 mm
src, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
blob, at, table = b"", 0, {}
for name in ["base_link", "top_plate", "user_rail", "bumper", "wheel"]:
    raw = (src / f"{name}.stl").read_bytes()
    n = struct.unpack_from("<I", raw, 80)[0]
    assert len(raw) >= 84 + 50 * n, f"{name}: not a binary STL"
    tri = np.frombuffer(raw, np.dtype([("f", "<f4", 12), ("a", "<u2")]), n, 84)["f"][:, 3:]
    assert np.abs(tri).max() * SCALE < 32767, name
    blob += np.round(tri * SCALE).astype("<i2").tobytes()
    table[name] = [at, n * 3]
    at += n * 3
    p = tri.reshape(-1, 3); print(name, n, p.min(0).round(3), p.max(0).round(3))
out.write_text(json.dumps({"scale": SCALE, "parts": table, "data": base64.b64encode(blob).decode()}))
