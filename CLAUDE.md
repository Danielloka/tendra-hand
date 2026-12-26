# CLAUDE.md — Project context for Claude

> Keep this file up to date. When hardware, pins, conventions or decisions change, update it in the same step.
> This root file holds what matters in every session. Details live in the folder files (see "Where the details live"); put new facts in the most specific one.

## Project

- **Name:** **Tendra Hand** (chosen 2026-09-26). Note: an unrelated open-source project "Tendra H1" (github.com/aymankhayat/tendra-h1-robotic-hand) already uses the name. The owner chose to keep it; revisit before registering a company or trademark.
- **Ultimate goal (owner, 2026-09-28):** a robot that can do what humans do (cook, do chores, use tools) **as well as a human**, with the **hand as the focus**. Not just picking things up, but understanding and carrying out complex, multi-step tasks. Path: hand → senses → learned skills → task understanding (VLA models, planning) → arm and body in real homes (`docs/roadmap.md`).
- **First body (owner, 2026-09-28):** two arms with two Tendra hands on a fixed pole (bimanual station). AI research hub: `research/ai/` (vision + layered AI architecture, staged roadmap, maths, resources, ideas). Keep it current.
- **State-of-the-art hand research** (2026-09-30): `research/references/hands/` (README = overview + prioritised plan; the main gap vs 1X NEO and others is fingertip force, ~3.4 N vs 45–80 N). Check it before making hand design decisions.
- **First step:** an open-source, tendon-driven, 3D-printed robotic hand with the same DOF as a human hand. The owner wants to become a robotics entrepreneur; this repo is the main research hub and project-management center.
- **Everything is open source:** CAD/3D files, firmware, software, AI models, research. It is published in a public GitHub repo and on a project website.
- **Language:** all docs, code and comments in English.
- **The hand (owner, 2026-12-26):** the only active hand is Fusion **"Tendra Hand - full hand"** (called V1 in code: `tendra.joints.V1`, `sim/models/tendra_hand_v1.xml`): 20 joints on 16 Feetech HLS3606M servos. **Everything older is inactive in `archive/`**: V0 (thumb + index), the old firmware, wrist model, arms, grasping, postures, training and serial link. Don't use, edit, test or copy numbers from `archive/` unless the owner asks. The firmware and grasping will be rebuilt from scratch.
- **Current phase:** build the real hand (Phase 2 in `docs/roadmap.md`), then new firmware and new grasping for it.

## Working with the owner

- They are **learning**, so briefly explain key concepts (what and why) as you go, without lecturing.
- **Ask before big structural changes**: moving or renaming folders, changing the robot model, changing protocols, adding licenses, pushing to GitHub.
- Work **step by step**. After each step, say what you did, what you verified, and what's next.
- Hardware safety: never write firmware that moves motors on boot without a command. Keep coil current and power limits in mind.
- Log findings, experiments and decisions in `research/log.md` (dated entries).
- **Agents and subagents are allowed** (owner, 2026-09-29): Claude may spawn agents/subagents (e.g. Explore, Plan, general-purpose, forks, and the project agents in `.claude/agents/`) whenever they help, such as parallel research, broad codebase searches, or reviews, without asking first. This holds in **every session, and for the agents themselves** (owner, 2026-12-24): an agent may spawn its own subagents when a separate part of its task gains from it. The rules above still apply to all their work, and a subagent gets no more freedom than its parent: a report-only reviewer's subagents also only report. Pass the limits on in the prompt (including at most 2 heavy processes in total on the owner's machine), and check results before reporting them. Every file in `.claude/agents/` must list `Agent` in `tools:`, new ones too.
- **Model choice for agents** (owner, 2026-10-02): the main session runs on **Opus** (the owner starts it that way). Agents, subagents and agent-team members should use **Sonnet for most tasks** (searches, reading, routine edits, tests, docs, website checks) and **Opus only when needed** (hard design or maths decisions, tricky debugging, architecture, safety-critical firmware, anything where a wrong answer is costly). Set `model: "sonnet"` or `"opus"` on the Agent call accordingly; default to Sonnet.

## Where the details live

Claude Code loads a folder's `CLAUDE.md` automatically when Claude reads files in that folder. If a task touches a folder before you have read anything there (e.g. planning), read its `CLAUDE.md` first.

| File | What's in it |
|---|---|
| `hardware/CLAUDE.md` | The standard hand in Fusion and its export, fingertips and wiring, wrist link, forearm, printing checks |
| `firmware/CLAUDE.md` | ESP32-S3 pin constraints, power limits, servo bench test, fingertip firmware, notes for the firmware rebuild |
| `sim/CLAUDE.md` (also loaded from `software/`) | The MuJoCo models (right + left), PC software, webcam teleop |
| `archive/README.md` | What is inactive, and how to bring a part back |
| `website/CLAUDE.md` | Website stack, design system, pages, logo, 3D hand, docs host, hosting, SEO |

## Claude Code setup (2026-12-02)

- **Hooks** (`.claude/settings.json` → `.claude/hooks/guard.mjs`, Node). They enforce rules every time, even if Claude forgets:
  - Edits under `archive/hardware/robot_description/fusion_export/` are **blocked** (V0's raw export stays unedited).
  - `git commit` / `git merge` on `main` (or right after switching to it) is **blocked**; `scripts/publish-main.sh` is the only way onto main.
  - After a Python edit, `ruff format` formats **only the edited lines** (many files aren't fully formatted yet, so whole-file formatting would add noise to diffs). A new file is formatted whole.
  - After editing a converter, `v1_export/` or the router, Claude gets a reminder to regenerate the models in order; after a firmware edit, a safety reminder.
- **Tendra hub changes** (owner, 2026-12-24): the owner chats with Claude in their private hub. Changes and ideas they approve there are committed by a cloud task to the branch `claude/hub-changes` of the private repo (ideas: `research/hub-ideas.md`). A SessionStart hook (`.claude/hooks/hub-changes.mjs`) lists what is not in `dev` yet: tell the owner, and merge into `dev` only after a yes.
- **Skills** in `.claude/skills/` (recipes Claude loads only when needed; the owner can start them with `/name`): `/media-inbox`, `/regen-models`, `/log-entry`, and `/publish-main` (owner-only: Claude can't start it by itself). When a workflow changes, update its skill.
- **Project agents** in `.claude/agents/`: website reviewers (design, accessibility, performance, code) and `firmware-safety-reviewer` (Opus; run it before committing or flashing any firmware change). Added 2026-12-15: `mechanical-design-reviewer` (Opus; before printing or ordering), `electronics-reviewer` (Opus; before powering, ordering or soldering), `spec-sync-checker` (facts that disagree across files), `sim-model-validator` (after `/regen-models`), `research-scout` (free web/GitHub/arXiv research, sourced). Added 2026-12-18: `security-reviewer` (Opus; website backend, Supabase RLS/grants/functions/keys via read-only MCP, secrets in git, headers, dependencies, privacy, remote robot control; run it before deploying any backend, Supabase or env change). All reviewers report verified findings (file:line or a measured number) separately from marked *ideas*. Folder-specific notes go in the folder's `CLAUDE.md`, not here.

## Owner's machine

| Item | Value |
|---|---|
| OS | Windows 11 Pro Education (Norwegian locale) |
| CPU / RAM | Intel i3-1125G4 (4 cores), 16 GB |
| GPU | Intel UHD (integrated). **No NVIDIA**, so Isaac Sim/Lab can't run locally; use MuJoCo on CPU, and cloud GPUs for heavy training later |
| Python | system 3.14.6; `uv` installed. Project uses a **uv-managed venv with Python 3.12** for library compatibility |
| Firmware tools | **PlatformIO** with the Arduino framework: VS Code extension (owner) + PlatformIO Core 6.2 CLI via `uv tool` (`pio`, used by Claude to build and flash) |
| Animation effects | **Off** in Windows (checked 2026-09-28), so browsers report `prefers-reduced-motion: reduce` and the website shows its static, no-motion version. Use the homepage's "Play animation" button (remembered per browser), or turn Animation effects on in Settings → Accessibility → Visual effects. |
| Smart App Control | Turned **off** (2026-09-26); it had blocked MuJoCo's DLLs. Verified: MuJoCo 3.14.0 imports on Python 3.12 via uv. |

Shell notes: use forward slashes / Git Bash syntax in the Bash tool. The project path has no spaces.
Tidy root: `.git`, `.venv`, `.gitignore` and `.gitattributes` have the Windows *hidden* attribute. pytest/ruff caches live in `.venv/` (set in `pyproject.toml`). Keep new tool caches out of the root too.

## Hardware at a glance

- **V1 (designed, being built):** 20 joints / 16 Feetech **HLS3606M** servos on a half-duplex bus via the FE-URT board (first 3 = index finger, IDs 1–3, on the bench 2026-12-15). 4 fingers × (`mcp_abd`, `mcp_flex`, `pip`, `dip`) + a 4-DOF thumb (`cmc_rot`, `cmc_flex`, `mcp_flex`, `ip`); each finger's DIP is coupled to its PIP by a rigid bar (DIP ≈ 0.75 × PIP), so it has no servo. Servo ID = protocol order = MuJoCo actuator order: 1–3 index (pip, mcp_flex, mcp_abd), 4–7 thumb (ip, mcp_flex, cmc_flex, cmc_rot), 8–10 middle, 11–13 ring, 14–16 little. Needs a 5–6 V supply sized for the torque limits (≈ 13 A worst case). Source in code: `tendra.joints.V1`. The old servo firmware is in `archive/firmware/`.
- **Servos:** all **Feetech HLS3606M** (owner; Feetech sponsors them). The sim's actuator strength is still SCS0009's. The real hand has a rigid wrist link; a moving wrist (2 more servos) comes later. Details: `hardware/CLAUDE.md`.
- **Sign convention:** **positive = closing the hand, negative = opening.** `q = 0` means the joint is straight (manual homing pose). Flexion: positive bends toward the palm side (−Y in the model). `thumb_cmc_rot`: positive swings the thumb across the palm (opposition, toward −X), range −100°…+40°, 0° = thumb straight out of the palm. `index_mcp_abd`: positive moves the index toward the thumb (+X). The physical motor direction for "positive" must be verified per motor during calibration.
- **Firmware safety (always):** all motor outputs LOW as the very first thing in `setup()`; torque off at boot; nothing moves before a command; PSRAM stays disabled. Constraints: `firmware/CLAUDE.md`.
- **Sensing:** fingertip touch designed (2026-12-06), not built: 5 taxels per finger (2 × 2 pad + tip top), MLX90393 under N52 magnets in a two-layer silicone cap, flex PCB TT5, bench firmware `tactile_bench`, PC `tendra.tactile`. **Current direction (2026-12-22): fingertip v3**, a stiff sensing shell on silicone pads over 4 magnets. **Full tip since 2026-12-23 (not built):** + 8 × 11 resistive touch grid + accelerometer, one flex, STM32G031 in the tip (`hardware/cad/fingertip_v3/FULL_TIP.md`, `hardware/electronics/fingertip_v3_flex/`, firmware env `fingertip_v3`, PC `tendra.fingertip` + `tendra.tip_update`). **2026-12-24:** Hall chip changed to TLE493D-W2B6 (owner; the old one is discontinued), BOM in the flex folder, wiring tip → palm hub (RP2350) → USB in `hardware/electronics/hand_wiring/`; nothing ordered or built yet. **Fingertip v2 / TT6 (paused), planned 2026-12-15, in CAD (2026-12-16, `TENDRA_TIP=v2`, all checks pass):** + an 8 × 8 capacitive array on a sheet ~1 mm under the surface, an accelerometer for slip, and one MSP430FR2676 per tip (UART to a palm RP2350 hub); plan `research/experiments/2026-12-15-dense-tactile-tip/PLAN.md`. Details: `hardware/CLAUDE.md`. A camera for vision-based grasping comes later.

## Repository layout

```
hardware/   cad/ (CadQuery parts, fusion_scripts/ = Fusion API scripts, full_hand.py = real hand -> v1_export, tests/) · print/ (STL) · electronics/ · robot_description/v1_export/ (STLs, joints, tendon routes)
firmware/   PlatformIO project for the ESP32-S3
sim/        MuJoCo models, converter, viewer, webcam teleop
software/   PC-side Python: Hand API, control, calibration, AI
docs/       roadmap and guides
research/   log.md, experiments, references
website/    project website (Next.js app + design system)
media/      photos, videos, screenshots, diagrams + catalog.json (the one place for project pictures)
archive/    INACTIVE: old hands, firmware, simulation, grasping (paths mirror the root)
cloud-claude/ (dev only) studies by Claude agent teams in cloud sessions (dated folders; not decisions). 2026-11-04-v1-wrist/ = 2-DOF wrist research
```

Every folder has a README explaining what goes there. Keep them current.

## Branches (set up 2026-12-02)

- **`dev`** = the working branch with everything. **Do all work and commits on `dev`.**
- **Two GitHub repos (owner, 2026-12-24):** `origin` = `tendra-hand`, public, gets only `main`. `private` = `Tendra-Hand-Dev`, private, gets `dev` (`git push private dev`; it is dev's upstream). **Never push `dev` to `origin`**: it holds the business plan and other private notes. The old public `dev` stopped on 2026-12-16; public links to `blob/dev/` still point there.
- **`main`** = the clean public branch (what GitHub visitors and Vercel see). Never commit to it by hand: `bash scripts/publish-main.sh` (on a clean `dev`) copies dev's files onto main as one commit "Publish from dev (<sha>)", minus the dev-only paths listed in the script: `research/`, `cloud-claude/`, `scripts/`, `website/{PLAN,FILL-IN,SEO,DEPLOY}.md`, `archive/sim/colab/{make_bench_file,warp_benchmark}.py`, `archive/sim/grasp_teleop.py`, `media/inbox/`, `media/process_inbox.py`. Publish when the owner asks (pushing still needs their OK). **Website-only publish** (owner, 2026-12-18): `bash scripts/publish-main.sh --only website` copies just `website/` (commit "Publish website from dev (<sha>)") and leaves the rest of main as it was; use it when the owner wants a site change live without publishing other work.
- Never merge `dev` into `main` (it would bring the dev-only paths back).
- Public docs must not link to dev-only files relatively: link to `https://github.com/Danielloka/tendra-hand/blob/dev/...`. The public research summary is `docs/research.md`; update it when a big decision or lesson lands in `research/log.md`.
- Vercel builds production from `main`, so website changes go live only after a publish + push.

## Media (photos, videos, screenshots)

- **All project pictures live in `media/`** (added 2026-09-29): `photos/`, `videos/`, `screenshots/`, `diagrams/`, described in `media/catalog.json`. Rules and fields: `media/README.md`.
- The owner drops raw files in `media/inbox/` (git-ignored). "Process the media inbox" means: run `uv run python media/process_inbox.py` (upright, ≤ 2000 px, **EXIF/GPS stripped**, date-named, catalog entry with `todo`), then **look at each file** with Read, rename it to `YYYY-MM-DD-short-subject.ext`, fill in `description`, `alt`, `caption`, `tags`, `hand`, remove `todo`, and suggest where to use it (e.g. which `gallery.json` placeholder it replaces).
- To find a picture, search `catalog.json` (descriptions, tags) rather than opening files. When a picture is used somewhere, add that file to its `used_in`.
- The website gets a copy in `website/public/media/` (git-ignored, copied by `scripts/sync-styleguide.mjs` on `npm run dev`/`build`), served at `/media/<folder>/<file>`. Repo Markdown links use relative paths to `media/`.
- Never commit media with GPS data; no faces or private homes without permission. Media is CC BY 4.0.

## Robot model (summary)

- **Source of truth: the Fusion design "Tendra Hand - full hand"** (owner, 2026-12-26). `v1_export/`, the sim models, joint limits and drum ratios are made from it (`hardware/CLAUDE.md`, "The standard hand"). Fixes go in the converter scripts, never in the generated files.
- Generated models are committed in `sim/models/` (`tendra_hand_v1.xml` and its left mirror). `uv run pytest` fails if one is stale. Regeneration order after changing `v1_export/`: `hardware/cad/mirror_export.py` → `sim/convert_v1.py`.

## Software architecture

- **PC:** high-level control, AI, simulation, digital twin (Python).
- **ESP32:** low-level motor control only (C++/Arduino, PlatformIO).
- **Hardware abstraction layer (HAL):**
  - Firmware: to be rebuilt; joint-level code never talks to pins directly.
  - PC has a `Hand` interface: `SimHand` (MuJoCo) now; a real-hand backend comes with the new firmware.
- **All joint commands are in joint space**, SI units (rad). The ESP32 converts to servo ticks using per-joint calibration.
- **PC side:** Python package `tendra` in `software/tendra` (installed editable by `uv sync`). Joint names and limits live in `tendra/joints.py`; tests check that they match the MJCF. The new firmware must match them too.

## Website (summary)

Next.js app in `website/`, light Apple-like design with one blue accent `#0066CC` (no orange), all text in `website/content/`, visionary tone. Hosted on Vercel from `main`; docs at `docs.tendrahand.com`. Everything else: `website/CLAUDE.md`.

## Licensing (decided 2026-09-26)

- Code (firmware, Python, sim, AI code/models): **Apache-2.0**, in root `LICENSE`
- Hardware (`hardware/`): **CERN-OHL-S-2.0**, in `hardware/LICENSE`
- Docs/research/website text (`docs/`, `research/`): **CC BY 4.0**, in `docs/LICENSE`
- Never use NonCommercial licenses. Check third-party licenses before copying code or designs in.

## Conventions

- Units: SI everywhere in code (m, kg, s, rad). Degrees only in UIs and human-facing docs.
- Joint names: `<finger>_<joint>[_<motion>]`, e.g. `index_mcp_flex`, `thumb_cmc_rot`.
- Python: 3.12, `uv`, formatted with `ruff`, type hints, `pytest` for tests.
- Firmware: PlatformIO, Arduino framework, C++17, one class per driver.
- Commits: small, descriptive, imperative ("Add ULN2003 stepper driver"). Never push without asking.
- Research: dated entries in `research/log.md`.
