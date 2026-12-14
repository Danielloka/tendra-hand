---
name: media-inbox
description: Process new photos, videos and screenshots the owner dropped in media/inbox/ — strip EXIF/GPS, resize, name, catalog and describe them. Use when the owner says "process the media inbox", "I added photos", or similar.
---

# Process the media inbox

Rules and catalog fields: `media/README.md`. Media is public (CC BY 4.0), so privacy comes first.

1. See what's waiting: `ls media/inbox/`. If it's empty, say so and stop.
2. Run `uv run python media/process_inbox.py` (add `--with pillow-heif` after `uv run` for iPhone HEIC files). It turns photos upright, shrinks them to ≤ 2000 px, **strips EXIF/GPS**, moves them into `photos/`, `screenshots/`, `videos/` or `diagrams/` with a date name, and adds a catalog entry marked `todo`.
3. For every catalog entry with `todo`: **look at the file** with Read (don't guess from the name).
   - Stop and ask the owner before keeping anything with a face, a private home, a screen showing personal data, or anything else that shouldn't be public. Offer `"public": false` or deletion.
   - Rename it to `YYYY-MM-DD-short-subject.ext` (keep the date) and update the entry's path.
   - Fill in `description` (what it shows, for search), `alt` (short, for screen readers), `caption` (one friendly sentence), `tags`, `hand` (`v0`, `v1` or none), then remove `todo`.
4. Check that `media/catalog.json` is still valid JSON: `uv run python -c "import json; json.load(open('media/catalog.json', encoding='utf-8'))"`.
5. Suggest where each file could go: a `TODO` placeholder in `website/content/data/gallery.json`, a journey chapter, a doc page or a README. When one gets used, add that file to its `used_in`.
6. Report: what was added, anything held back for privacy, and the suggestions. Don't commit unless the owner asks.
