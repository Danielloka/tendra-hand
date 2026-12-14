---
name: log-entry
description: Add a dated entry to research/log.md (the lab notebook) for a finding, experiment or decision, and update docs/research.md when it's a big decision or lesson. Use after an experiment, a measurement, a design decision, or when the owner says "log this".
---

# Add a research log entry

`research/log.md` is the project's lab notebook: **newest entry at the top**, right under the entry template.

1. Write the entry in this form (English, plain words, real numbers, no fluff):
   ```
   ## YYYY-MM-DD: Short title
   **Goal:** what we wanted to find out or do (say "owner:" if it was their request or decision)
   **Setup:** hardware, software versions, settings (skip if obvious)
   **Result:** what happened: numbers, files, photos (link media/ files), plots
   **Conclusion / next:** what we learned and what to try next
   ```
   Use today's date. If an entry with the same date and topic already exists, extend it instead of adding a second one.
2. Link files with repo paths in backticks (e.g. `research/experiments/2026-12-02-x/`). Put bigger experiments in their own dated folder under `research/experiments/`.
3. If it's a **decision or lesson that matters publicly** (a design choice, a dropped idea, a key number): also add a short line to `docs/research.md` (the public summary on main; it must not link relatively to `research/`).
4. If it changes a fact Claude relies on (hardware, pins, conventions, a decision), update the right `CLAUDE.md` too: the root for project-wide rules, otherwise `hardware/`, `firmware/`, `sim/` or `website/CLAUDE.md`.
5. Tell the owner what was logged and where.
