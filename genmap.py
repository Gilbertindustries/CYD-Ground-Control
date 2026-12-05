import json, math, os

W, H = 320, 160
HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "ne_land.geojson")) as f:
    geo = json.load(f)

edges = []
def add_ring(ring):
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i][0], ring[i][1]
        x2, y2 = ring[(i + 1) % n][0], ring[(i + 1) % n][1]
        edges.append((float(y1), float(y2), float(x1), float(x2)))

for feat in geo["features"]:
    g = feat.get("geometry")
    if not g:
        continue
    if g["type"] == "Polygon":
        for ring in g["coordinates"]:
            add_ring(ring)
    elif g["type"] == "MultiPolygon":
        for poly in g["coordinates"]:
            for ring in poly:
                add_ring(ring)

E = len(edges)
minla = min(e[0] for e in edges); maxla = max(e[0] for e in edges)
print(f"edges={E} latrange={minla}..{maxla}")

bmp = bytearray(W * H // 8)
for y in range(H):
    lat = 90.0 - ((y + 0.5) / H) * 180.0
    xs = []
    for la1, la2, lo1, lo2 in edges:
        if (la1 <= lat < la2) or (la2 <= lat < la1):
            t = (lat - la1) / (la2 - la1)
            xs.append(lo1 + t * (lo2 - lo1))
    xs.sort()
    for k in range(0, len(xs) - 1, 2):
        x0 = int(math.floor((xs[k] + 180.0) / 360.0 * W))
        x1 = int(math.ceil((xs[k + 1] + 180.0) / 360.0 * W)) - 1
        x0 = max(0, x0); x1 = min(W - 1, x1)
        for x in range(x0, x1 + 1):
            bit = y * W + x
            bmp[bit >> 3] |= 1 << (bit & 7)

def is_land(lon, lat):
    x = min(W - 1, max(0, int((lon + 180.0) / 360.0 * W)))
    y = min(H - 1, max(0, int((90.0 - lat) / 180.0 * H)))
    bit = y * W + x
    return (bmp[bit >> 3] >> (bit & 7)) & 1

checks = [(20,0,'Africa',1),(-100,40,'USA',1),(134,-25,'Australia',1),
          (100,45,'China',1),(-58,-20,'Brazil',1),(-150,0,'Pacific',0),
          (80,-30,'IndianOcean',0),(-40,25,'Atlantic',0),(-95,45,'N_America',1),
          (10,60,'Europe',1),(135,-25,'Australia2',1),(-70,45,'Canada',1)]
fails = 0
for lon, lat, name, exp in checks:
    got = is_land(lon, lat)
    ok = "OK" if got == exp else "FAIL"
    if got != exp: fails += 1
    print(f"check {name} exp={exp} got={got} {ok}")

land = sum(bin(b).count("1") for b in bmp)
print(f"landPixels={land}")

out = os.path.join(HERE, "src", "worldmap.h")
with open(out, "w") as f:
    f.write("// Auto-generated world land mask (Natural Earth 110m land, public domain).\n")
    f.write("// Equirectangular, 320x160, full -180..180 lon / 90..-90 lat.\n")
    f.write("// 1 bit/pixel, LSB-first: byte = y*40 + x/8, bit = x%8.  1 = land.\n")
    f.write("#pragma once\n#include <stdint.h>\n#define WM_W 320\n#define WM_H 160\n")
    f.write("static const unsigned char WORLD_MAP[6400] = {\n")
    for y in range(H):
        row = ",".join(f"0x{bmp[y*(W//8)+b]:02X}" for b in range(W // 8))
        f.write("  " + row + ",\n")
    f.write("};\n")
    f.write("static inline int wmLand(int px, int py) {\n")
    f.write("  if (px<0||px>=WM_W||py<0||py>=WM_H) return 0;\n")
    f.write("  int b = py*WM_W+px; return (WORLD_MAP[b>>3]>>(b&7))&1;\n}\n")
print("wrote", out)

if fails or not (8000 <= land <= 60000) or minla > -85 or maxla < 80:
    print(f"VALIDATION FAILED fails={fails}"); raise SystemExit(1)
print("VALIDATION OK")

