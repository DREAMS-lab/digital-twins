#!/usr/bin/env bash
# Mutation checks on the staged registry copy: each must make a test fail.
CTR=digital-twin-aquatic
docker exec "$CTR" bash -lc '
  S=/tmp/regtest; cd $S/udrone/behaviours
  run() {  # label, sed expr on a fresh copy of skills.yaml, test command
    cp $S/udrone/registry/skills.yaml /tmp/skills.bak
    sed -i "$2" $S/udrone/registry/skills.yaml
    if eval "$3" >/tmp/mut.out 2>&1; then echo "MISSED $1"; else echo "caught $1: $(tail -1 /tmp/mut.out)"; fi
    cp /tmp/skills.bak $S/udrone/registry/skills.yaml
  }
  L="CORAL_REGISTRY=$S/udrone/registry python3 $S/dreams/deploy/test_coral_registry.py"
  run "language action dropped" "s/language: \[coverage, survey\]/language: [coverage]/" "$L"
  run "field dropped"           "s/fields: \[diameter_m, radius_m,/fields: [radius_m,/" "$L"
  run "bound edited"            "s/bounds: \[0.0, 1.0\]/bounds: [0.0, 0.9]/" "python3 test_skill_registry.py"
  run "default edited"          "s/standoff_m:      {default: 1.5/standoff_m:      {default: 1.6/" "python3 test_skill_registry.py && python3 -c \"import skill_registry as r; assert r.param(\\\"approach_tag\\\",\\\"standoff_m\\\",env={})==1.5\""
'
