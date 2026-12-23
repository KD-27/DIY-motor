#!/bin/bash
# erc.sh <board folder>: electrical rules check plus a picture of the schematic
cd "$(dirname "$0")/../$1"; n=$1; CLI="/c/Program Files/KiCad/10.0/bin/kicad-cli.exe"; mkdir -p out
[ -f $n.kicad_pro ] || echo "{\"meta\":{\"filename\":\"$n.kicad_pro\",\"version\":3}}" > $n.kicad_pro
"$CLI" sch erc --severity-all --format json -o out/erc.json $n.kicad_sch >/dev/null
python - <<'P'
import json,collections
d=json.load(open("out/erc.json")); c=collections.Counter(); ex={}
for s in d["sheets"]:
    for v in s["violations"]: c[v["severity"],v["type"]]+=1; ex.setdefault(v["type"],v["description"]+" | "+"; ".join(i["description"] for i in v["items"][:2]))
for k,n in c.items(): print(n,k,ex[k[1]][:230])
print("ERC", "PASS" if not c else "%d findings"%sum(c.values()))
P
"$CLI" sch export pdf -o out/$n-schematic.pdf $n.kicad_sch >/dev/null; python -c "
import pymupdf;p=pymupdf.open('out/$n-schematic.pdf')[0];p.get_pixmap(dpi=${2:-110}).save('out/sch.png')"
