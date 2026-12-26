---
name: publish-main
description: Publish the dev branch onto the clean public main branch with scripts/publish-main.sh, after safety checks. Only when the owner explicitly asks to publish.
disable-model-invocation: true
---

# Publish dev → main

`main` is the public branch (GitHub visitors, Vercel production). It only gets one commit per publish from `scripts/publish-main.sh`, which copies dev minus the dev-only paths. Never merge dev into main and never commit on main by hand (a hook blocks it). Rules: root `CLAUDE.md` → "Branches".

1. Be on `dev` with a clean tree: `git branch --show-current`, `git status --porcelain`. If there are changes, ask the owner whether to commit them first.
2. Checks before publishing:
   - `uv run pytest -q` passes (run in the background, ~3 min).
   - If `website/` changed since the last publish (`git diff --stat main..dev -- website`): `cd website && npm run typecheck && npm run lint && npm run build`.
   - Public docs don't link relatively to dev-only paths (`research/`, `cloud-claude/`, `scripts/`, the internal website notes): `grep -rnE "\]\((\.\./)*(research|cloud-claude|scripts)/" docs website/content README.md`. Those links must point at `https://github.com/Danielloka/tendra-hand/blob/dev/...`.
   - Nothing private is about to go public: no `.env`, keys, or media marked `"public": false` that a public page uses.
3. Run `bash scripts/publish-main.sh`. If the owner asks to publish **only the website**, run `bash scripts/publish-main.sh --only website` instead (only `website/` changes on main; the website checks in step 2 are enough, pytest can be skipped).
4. Show the result: `git show --stat main | head -40`.
5. **Don't push.** Ask the owner: "Push `main` to the public GitHub repo? (`git push origin main`)". Vercel deploys production from main after the push. `dev` goes only to the private repo (`git push private dev`), never to `origin`.
