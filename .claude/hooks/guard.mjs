// Claude Code hooks for the Tendra Hand repo (see CLAUDE.md → "Claude Code setup").
// Usage (from .claude/settings.json): node guard.mjs pre-edit | pre-bash | post-edit
// Claude Code passes the tool call as JSON on stdin.
//   exit 2 + stderr  → the tool call is blocked and the message goes to Claude (PreToolUse)
//   JSON on stdout   → extra context for Claude (PostToolUse)
// Any unexpected error exits 0, so a broken hook never blocks work.

import { execFileSync } from "node:child_process";
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";

const mode = process.argv[2];

function readStdin() {
  try {
    return JSON.parse(readFileSync(0, "utf8") || "{}");
  } catch {
    return {};
  }
}

const norm = (p) => (p || "").replace(/\\/g, "/");

function block(msg) {
  process.stderr.write(msg + "\n");
  process.exit(2);
}

function addContext(msg) {
  process.stdout.write(
    JSON.stringify({
      hookSpecificOutput: { hookEventName: "PostToolUse", additionalContext: msg },
    }),
  );
}

function editedPaths(input) {
  const ti = input.tool_input || {};
  return [ti.file_path, ti.notebook_path].filter(Boolean).map(norm);
}

// --- PreToolUse on Edit/Write: keep the raw Fusion export unedited -------------------
function preEdit(input) {
  for (const p of editedPaths(input)) {
    if (p.includes("/hardware/robot_description/fusion_export/")) {
      block(
        "Blocked: hardware/robot_description/fusion_export/ is the raw Fusion export and must stay " +
          "unedited (CLAUDE.md). Put the fix in the converter (sim/convert.py) instead.",
      );
    }
  }
}

// --- PreToolUse on Bash/PowerShell: no commits or merges on main ---------------------
function currentBranch(cwd) {
  try {
    return execFileSync("git", ["rev-parse", "--abbrev-ref", "HEAD"], {
      cwd: cwd || process.cwd(),
      encoding: "utf8",
      stdio: ["ignore", "pipe", "ignore"],
    }).trim();
  } catch {
    return "";
  }
}

function preBash(input) {
  const cmd = (input.tool_input || {}).command || "";
  if (!/\bgit\b[^;&|\n]*\b(commit|merge)\b/.test(cmd)) return;
  const switchesToMain = /\bgit\b[^;&|\n]*\b(checkout|switch)\s+(-\S+\s+)*main\b/.test(cmd);
  if (switchesToMain || currentBranch(input.cwd) === "main") {
    block(
      "Blocked: no commits or merges on `main` (CLAUDE.md → Branches). Work and commit on `dev`; " +
        "main only gets `bash scripts/publish-main.sh`, when the owner asks.",
    );
  }
}

// --- PostToolUse on Edit/Write: format edited Python lines + reminders ---------------
function ruffPath(root) {
  for (const rel of [".venv/Scripts/ruff.exe", ".venv/bin/ruff"]) {
    const p = path.join(root, rel);
    if (existsSync(p)) return p;
  }
  return null;
}

function lineRange(content, snippet) {
  if (!snippet) return null;
  const idx = content.indexOf(snippet);
  if (idx < 0) return null;
  const start = content.slice(0, idx).split("\n").length;
  const end = start + snippet.split("\n").length - 1;
  // ruff's "<a>-<b>" stops at the start of line b, so give an explicit end column.
  return `${start}:1-${end}:9999`;
}

function formatPython(input, file, root) {
  const ruff = ruffPath(root);
  if (!ruff || !existsSync(file)) return;
  const ti = input.tool_input || {};
  const run = (args) => {
    try {
      execFileSync(ruff, ["format", "--quiet", ...args, file], { cwd: root, stdio: "ignore" });
    } catch {
      /* syntax error or similar: leave the file as Claude wrote it */
    }
  };
  if (input.tool_name === "Write") return run([]);
  // Edit / MultiEdit: only the lines that were changed, so old unformatted code stays as is.
  const snippets = ti.edits ? ti.edits.map((e) => e.new_string) : [ti.new_string];
  for (const s of snippets) {
    const range = lineRange(readFileSync(file, "utf8"), s);
    if (range) run([`--range=${range}`]);
  }
}

function postEdit(input) {
  const root = norm(process.env.CLAUDE_PROJECT_DIR || input.cwd || process.cwd());
  const notes = new Set();
  for (const p of editedPaths(input)) {
    const rel = p.startsWith(root + "/") ? p.slice(root.length + 1) : p;
    if (rel.endsWith(".py") && !rel.includes("fusion_export/")) formatPython(input, p, root);

    if (
      /^sim\/convert(_v1|_v1_wrist)?\.py$/.test(rel) ||
      /^hardware\/robot_description\/v1_export\//.test(rel) ||
      /^hardware\/cad\/(mirror_export|tendon_router|dip_linkage)\.py$/.test(rel)
    ) {
      notes.add(
        "Model source changed: regenerate before finishing, in this order: " +
          "`uv run python hardware/cad/mirror_export.py` → `uv run python sim/convert.py` (v0 only) / " +
          "`uv run python sim/convert_v1.py` → `uv run python sim/convert_v1_wrist.py`, then `uv run pytest`.",
      );
    }
    if (/^firmware\/(src|include)\//.test(rel)) {
      notes.add(
        "Firmware edited (safety-critical): nothing may move on boot without a command; all motor " +
          "outputs LOW first in setup(); respect the pin constraints in firmware/CLAUDE.md. Build with " +
          "`pio run` in firmware/. If joint names/limits changed, update software/tendra/joints.py too.",
      );
    }
  }
  if (notes.size) addContext([...notes].join("\n"));
}

try {
  const input = readStdin();
  if (mode === "pre-edit") preEdit(input);
  else if (mode === "pre-bash") preBash(input);
  else if (mode === "post-edit") postEdit(input);
} catch {
  /* never block on a hook bug */
}
process.exit(0);
