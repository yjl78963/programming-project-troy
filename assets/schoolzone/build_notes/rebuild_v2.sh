#!/bin/bash
set -e
export UE4_ROOT=/home/builder/work/UnrealEngine_4.26
cd /home/builder/work/carla
rm -rf Unreal/CarlaUE4/Content/SchoolZone
make import
P=Unreal/CarlaUE4/Content/SchoolZone/Config/SchoolZone.Package.json
python3 - "$P" <<'PY'
import json, os, sys
p = sys.argv[1]; d = json.load(open(p))
root = "Unreal/CarlaUE4/Content/"
for pr in d["props"]:
    n = pr["name"]; folder = pr["path"].rsplit("/", 1)[0]
    pr["path"] = "%s/%s_%s.%s_%s" % (folder, n, n, n, n)
    f = root + folder[len("/Game/"):] + "/%s_%s.uasset" % (n, n)
    print(pr["path"], "EXISTS" if os.path.exists(f) else "MISSING " + f)
    assert os.path.exists(f)
json.dump(d, open(p, "w"), indent=4)
print("JSON_FIXED")
PY
mv -f Dist/SchoolZone_0.9.15-dirty.tar.gz Dist/SchoolZone_v1_nosign.tar.gz 2>/dev/null || true
make package ARGS="--packages=SchoolZone"
ls -la Dist/
echo "BOARD_FILES=$(tar -tzf Dist/SchoolZone_0.9.15-dirty.tar.gz | grep -c 'SchoolZoneBoard_SchoolZoneBoard')"
tar -tzf Dist/SchoolZone_0.9.15-dirty.tar.gz | grep -q 'SchoolZoneBoard_SchoolZoneBoard'
echo V2_PKG_OK
