#!/usr/bin/env bash
# A workflow's result on master as one open issue
# (docs/book/src/reference/ci.md): a failed run opens "main is failing:
# <workflow>" (or comments on the open one); the next green run closes it. Pull requests skip the jobs their changes do not
# reach, so master, which runs every job, is where a skipped failure shows.
#
#   NEEDS='${{ toJSON(needs) }}' tools/ci-main-report.sh
#
# Needs GH_TOKEN (issues: write), GITHUB_REPOSITORY, GITHUB_WORKFLOW,
# GITHUB_SHA, GITHUB_SERVER_URL and GITHUB_RUN_ID (set by Actions).
set -euo pipefail

failed=$(jq -r 'to_entries[] | select(.value.result == "failure") | .key' <<<"$NEEDS")
title="main is failing: $GITHUB_WORKFLOW"
run="$GITHUB_SERVER_URL/$GITHUB_REPOSITORY/actions/runs/$GITHUB_RUN_ID"
issue=$(gh issue list -R "$GITHUB_REPOSITORY" --state open --search "in:title \"$title\"" --json number,title \
  --jq "map(select(.title == \"$title\"))[0].number // empty")

if [ -n "$failed" ]; then
  body=$(printf '%s on master failed at %s: %s\n\nFailed jobs:\n%s\n' \
    "$GITHUB_WORKFLOW" "$GITHUB_SHA" "$run" "$(sed 's/^/- /' <<<"$failed")")
  if [ -n "$issue" ]; then
    gh issue comment "$issue" -R "$GITHUB_REPOSITORY" --body "$body"
  else
    gh issue create -R "$GITHUB_REPOSITORY" --title "$title" --body "$body"
  fi
  echo "::error::$GITHUB_WORKFLOW failed on master: $(tr '\n' ' ' <<<"$failed")"
elif [ -n "$issue" ]; then
  gh issue close "$issue" -R "$GITHUB_REPOSITORY" --comment "Green again at $GITHUB_SHA: $run"
fi
