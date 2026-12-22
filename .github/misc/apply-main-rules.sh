#!/usr/bin/env bash
# Idempotently apply the main branch ruleset from .github/misc/rulesets/main.json.
# Usage: .github/misc/apply-main-rules.sh [--dry-run]
set -euo pipefail

repo_root="$(git rev-parse --show-toplevel)"
payload="${repo_root}/.github/misc/rulesets/main.json"
ruleset_name="main-protection"
dry_run=0
if [[ "${1:-}" == "--dry-run" ]]; then
  dry_run=1
fi

if [[ ! -f "${payload}" ]]; then
  echo "ruleset payload missing: ${payload}" >&2
  exit 2
fi
if [[ "${dry_run}" -eq 1 ]]; then
  echo "dry-run: would apply ${payload} to $(gh repo view --json nameWithOwner -q .nameWithOwner)"
  cat "${payload}"
  exit 0
fi

repo="$(gh repo view --json nameWithOwner -q .nameWithOwner)"
existing_id="$(gh api --paginate "repos/${repo}/rulesets" --jq ".[] | select(.name == \"${ruleset_name}\") | .id" | head -n 1)"
if [[ -n "${existing_id}" ]]; then
  echo "updating existing ruleset ${existing_id} on ${repo}"
  gh api --method PUT "repos/${repo}/rulesets/${existing_id}" --input "${payload}" >/dev/null
else
  echo "creating ruleset on ${repo}"
  gh api --method POST "repos/${repo}/rulesets" --input "${payload}" >/dev/null
fi
echo "ruleset ${ruleset_name} applied to ${repo}"
