#!/usr/bin/env bash
# Usage: remote_punchfix_cycle.sh <tag>
# Offline tests on the staged copy, deploy, then start the four-start smoke
# in the background under its own tag.
set -euo pipefail
TAG=$1
bash /tmp/punchfix/remote_punchfix_test.sh 2>&1 | grep -E ' ok$|compiled|skills_sha256|Error|Traceback|assert|FAIL'
bash /tmp/punchfix/remote_punchfix_deploy.sh | grep -E 'DEPLOY_DONE|CAMPAIGN_RUNNING|Error|Traceback'
sed -i 's/\r$//' /tmp/punchfix/remote_punchfix_smoke_go.sh
printf '#!/usr/bin/env bash\nTAG=%s bash /tmp/punchfix/remote_punchfix_smoke_go.sh\n' "$TAG" >/tmp/punchfix_smoke_$TAG.sh
bash /tmp/remote_bg.sh /tmp/punchfix_smoke_$TAG.sh /tmp/punchfix_smoke_launch_$TAG.log /tmp/punchfix_smoke.pid
