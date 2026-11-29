#!/usr/bin/env bash
# Stage /tmp/regtest_src in aquatic, write the theta-space extension (incumbent
# v+1) there, and copy the new incumbent + theta.json back to /tmp/regtest_src.
set -euo pipefail
CTR=digital-twin-aquatic
SRC=/tmp/regtest_src
STAGE=/tmp/regtest
find "$SRC" -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.sh' \) -exec sed -i 's/\r$//' {} +
docker exec "$CTR" rm -rf "$STAGE"
docker exec "$CTR" mkdir -p "$STAGE/udrone" "$STAGE/dreams"
docker cp "$SRC/udrone/." "$CTR:$STAGE/udrone/"
docker cp "$SRC/dreams/." "$CTR:$STAGE/dreams/"
docker exec "$CTR" bash -lc "
  set -e
  cd $STAGE/udrone/behaviours
  python3 -m py_compile run_hoop.py coral_behaviours.py skill_registry.py theta.py
  export UDRONE_REGISTRY=$STAGE/udrone/registry
  python3 skill_registry.py extend --note 'theta space extended with the hoop search / pass-through keys at their code defaults; Table III values unchanged'
  python3 skill_registry.py install --path $STAGE/udrone/behaviours/theta.json
"
docker cp "$CTR:$STAGE/udrone/registry/incumbent/." "$SRC/udrone/registry/incumbent/"
docker cp "$CTR:$STAGE/udrone/behaviours/theta.json" "$SRC/udrone/behaviours/theta.json"
ls -R "$SRC/udrone/registry/incumbent"
cat "$SRC/udrone/registry/incumbent/kiwanis-lake_xudrone.yaml"
