#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
repo=Dumul-KJH/me203-adaptive-racing
command -v gh >/dev/null || { echo 'Install GitHub CLI and authenticate first.'; exit 1; }
[ "$(gh api user --jq .login)" = Dumul-KJH ] || { echo 'Wrong GitHub account'; exit 1; }
if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then echo 'Existing git workspace; stop to avoid overwriting.'; exit 1; fi
# Fail closed on any response other than a confirmed 404. Never use an existing repo automatically.
if output=$(gh api "repos/$repo" 2>&1); then echo 'Repository already exists; stop.'; exit 1; fi
if ! printf '%s\n' "$output" | grep -q 'HTTP 404'; then printf '%s\n' "$output"; exit 1; fi
python3 -m unittest discover -s tests -v
git init -b main
git add .
git diff --cached --check
git commit -m 'chore: bootstrap ME203 racing collaboration'
gh repo create "$repo" --private --source=. --remote=origin --push
printf 'Created private repository: https://github.com/%s\n' "$repo"
