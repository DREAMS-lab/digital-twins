#!/usr/bin/env bash
# Stage the registry + behaviours in a scratch dir inside aquatic and run the
# offline tests there. Touches nothing the live sim reads.
set -euo pipefail
CTR=digital-twin-aquatic
SRC=/tmp/regtest_src
STAGE=/tmp/regtest
docker exec "$CTR" rm -rf "$STAGE"
docker exec "$CTR" mkdir -p "$STAGE/udrone" "$STAGE/dreams"
docker cp "$SRC/udrone/." "$CTR:$STAGE/udrone/"
docker cp "$SRC/dreams/." "$CTR:$STAGE/dreams/"
docker exec "$CTR" bash -lc "
  set -e
  find $STAGE -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.sh' \) -exec sed -i 's/\r$//' {} +
  cd $STAGE/udrone/behaviours
  echo '== hashes =='
  python3 -c '
import skill_registry as r, theta as th
print(\"theta_space_sha256\", r.theta_space_sha256())
print(\"theta_sha256\", th.sha256(r.load_incumbent()[\"theta\"]), r.theta_sha256(r.load_incumbent()[\"theta\"]))
'
  echo '== py_compile =='
  python3 -m py_compile coral_behaviours.py skill_registry.py theta.py \
    ../experiments/*.py && echo compiled
  for t in ${TESTS:-test_theta.py test_skill_registry.py}; do
    echo \"== \$t ==\"; python3 \$t
  done
  if [ -f $STAGE/dreams/deploy/test_coral_registry.py ]; then
    echo '== dreams test_coral_registry =='
    CORAL_REGISTRY=$STAGE/udrone/registry python3 $STAGE/dreams/deploy/test_coral_registry.py
    python3 $STAGE/dreams/deploy/test_full_mission_phrase.py
  fi
  if [ -n \"${CHECK:-}\" ]; then
    echo '== check =='; python3 skill_registry.py check
  fi
"
