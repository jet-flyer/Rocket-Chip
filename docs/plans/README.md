# Plans directory (`docs/plans/`)

This folder organizes engineering plans by lifecycle state.

## Folder layout

- **`active/`** — live plans that are approved or currently in work.
- **`historical/`** — completed or superseded plans. These files are frozen by repo policy (`docs/agents/PROTECTED_FILES.md`). Do not edit them except for rare factual or typo corrections with explicit approval.
- **`deferred/`** — shelved or future plans parked for later work. These files remain frozen until a new session reactivates them.

## Standing rule for code and scripts

**Code, CMake, and scripts must never read from `docs/plans/`.**

Plan documents change folders or retire over time. Live specification inputs, lookup tables, and codegen sources must sit beside their owning tool (for example `tools/stars_prox/spec/`) or in `starcom/standards/`.
