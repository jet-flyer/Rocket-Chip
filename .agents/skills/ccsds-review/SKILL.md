---
name: ccsds-review
description: "Run the CCSDS 4-part design and code review before implementing or closing out Starcom and Rocket-Chip telemetry, link-layer, or radio changes. Uses the local multi-color CCSDS shelf and query_ccsds.py."
---

# CCSDS 4-Part Review Protocol

Run this review before each implementation step and during step close-out. Use short, direct citations from the local shelf in `starcom/standards/ccsds/`.

## 1. Search the full active CCSDS shelf

1. Query `starcom/standards/ccsds/navigator/query_ccsds.py` before reading custom code or designing a fix:
   - List available cross-book topics with `--list-topics`, then run `--topic <name>`.
   - Inspect exact clauses with `--book <id> --clause <key>`.
   - Inspect Annex A conformance rows with `--pics <item-or-word>`.
   - Search across all books with `--search "<query>"`. Add `--normative-only` when you must isolate binding requirements.
2. Check across all active book colors (`starcom/standards/ccsds/README.md`):
   - **Normative** (`Blue`, `Magenta`, `Orange`): binding `shall` requirements and state tables.
   - **Non-normative / Informative** (`Green`, `Yellow`): architecture rationale, worked flows, and parameter interactions. Always check Green Books (`210.0-G-2`, `130.0-G-4`, `870.0-G-1`) before creating project logic. Mark every informative reference `[informative]`.
   - **Pre-normative drafts** (`Red`, `Pink`, `White`): upcoming specifications (`235.1-R-1`, `211.0-P-6.2`, `211.1-P-4.2`, `211.2-P-3.2`). Mark every draft reference `[draft]`.
   - **Obsolete** (`Silver`): never cite Silver Books for new design or fixes.
3. For CCSDS state tables, service interfaces, or MIB timers, verify against the indexed PDF text and `starcom/docs/COVERAGE.md` neighbors before adding any workaround.

## 2. Run the 4-part review checklist

Record answers to these four questions for every file or module in scope:

1. **PICS and requirement status:**
   - Which Annex A PICS items (`211.0-B-6`, `211.1-B-4`, `211.2-B-3`, `133.0-B-2`) and `starcom/docs/SHALL_MATRIX.md` rows apply to this change?
   - Does the change turn an unsupported or partial requirement into `Supported`, or introduce an exception that must be logged in `starcom/docs/CONFORMANCE.md`?
2. **Book violations:**
   - Does existing code or the proposed change contradict any normative `shall`, state-table transition, timer condition, or wire format?
   - Cite the exact book ID, clause number, and PDF page for every violation found.
3. **Implementation gaps:**
   - Which required transitions, conditions, Annex D notifications, or error paths are missing or unreachable in the code?
4. **House-made code check:**
   - Does any part of the logic look project-invented where an active CCSDS Blue, Green (`[informative]`), or Draft (`[draft]`) book already defines the mechanism, state variable, event, or formula?
   - Where a project-specific rule is truly necessary (for example, LoRa PHY substitutions or mission LOS sizing), mark it explicitly in code comments and `starcom/docs/CONFORMANCE.md` as a **project decision**, not a CCSDS requirement.

## 3. Refresh documentation after the step

1. Run `python starcom/standards/ccsds/navigator/build_navigator.py` when code citations change. Verify `starcom/docs/SHALL_MATRIX.md` preserves existing review statuses.
2. Run `python starcom/standards/ccsds/navigator/test_navigator.py` and `python starcom/standards/ccsds/verify_shelf.py` before committing.
