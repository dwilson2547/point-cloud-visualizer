#!/usr/bin/env bash
# The end-to-end tests (docs/reference-walks.md): scripts/e2e.sh [--full]
set -euo pipefail
cd "$(dirname "$0")/.."
[ "${1:-}" = "--full" ] && export PCV_E2E_FULL=1
unset SKIP_GOLDEN SKIP_DUAL
export PCV_REQUIRE_RECORDINGS=1
(cd "${PCV_RECORDINGS:-$HOME/pcv-recordings}" && sha256sum --check --quiet) < e2e/recordings.sha256 || {
  echo "The reference recordings are missing or not the right ones: docs/recordings.md" >&2
  exit 1
}
exec npx tsx --test --test-concurrency=1 e2e/walks.test.ts \
  test/golden-replay.test.ts test/merged-dual-replay.test.ts test/live-join.test.ts test/rko-walk.test.ts \
  test/spin-pairing.test.ts test/dual-head-extrinsics.test.ts test/deskew-worker.test.ts
