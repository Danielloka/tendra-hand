#!/usr/bin/env bash
# Copy the public part of `dev` onto `main` as one commit.
#
# `dev` holds everything (research, experiments, internal notes, tools); `main` is the clean public
# branch. Merging dev into main would bring the private paths back, so instead this script makes
# main's files equal to dev's, minus PRIVATE_PATHS, and commits that. Nothing is pushed.
#
#   bash scripts/publish-main.sh            # from a clean dev branch
#   git push origin main dev                # after checking `git show --stat main`
set -euo pipefail

# Paths that exist only on dev. Keep this list in sync with CLAUDE.md ("Branches").
PRIVATE_PATHS=(
  research
  cloud-claude
  scripts
  website/PLAN.md
  website/FILL-IN.md
  website/SEO.md
  website/DEPLOY.md
  sim/colab/make_bench_file.py
  sim/colab/warp_benchmark.py
  sim/grasp_teleop.py
  media/inbox
  media/process_inbox.py
)

cd "$(git rev-parse --show-toplevel)"
[ "$(git branch --show-current)" = dev ] || { echo "Run this on the dev branch." >&2; exit 1; }
[ -z "$(git status --porcelain)" ] || { echo "Commit or stash your changes first." >&2; exit 1; }

src=$(git rev-parse --short HEAD)
git switch -q main
# Make main's index and files equal to dev's (adds, changes and deletions), then drop private paths.
git read-tree -u --reset dev
# `git rm -f`, not rm -rf: it only touches tracked files, so ignored ones (media/inbox) survive.
git rm -r -q -f --ignore-unmatch -- "${PRIVATE_PATHS[@]}"

if git diff --cached --quiet; then
  echo "main is already up to date with dev ($src)."
else
  git commit -q -m "Publish from dev ($src)"
  echo "main: $(git log -1 --oneline)"
fi
git switch -q dev
