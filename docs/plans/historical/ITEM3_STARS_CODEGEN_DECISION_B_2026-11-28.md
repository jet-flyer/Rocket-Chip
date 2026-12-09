# Item 3: hand-written STARS chart, book words beside the code (decision B)

- **Date:** 2026-11-28 (America/Chicago)
- **Decision:** Council answer 2026-11-28, B chosen. Relayed by Nathan at 4:04 PM. Refinements by Duke at 4:05 PM.
- **Supersedes:** the converter parts of `ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md`: the flow in its table row for rule 3.C, rule 2.3 (the one-line book comment), and route steps 3.1 to 3.3 (input chart, `convert.py`, `book_check.py`). Everything else in that file stands: STARS generates the QP handlers, output is committed, STARS is not a firmware build step, never hand-edit generated code, `regenerate.py` and its `--check`, banners with the input hash.
- **Read together with:** `docs/tools/STARS_CODEGEN_APPROACH.md` (sections 13 and 14), `docs/plans/prox_half_duplex/project_rulings.md`.

## 1. What changes

| Route plan | Now |
|---|---|
| book chart (frozen) -> `convert.py` -> STARS input | the STARS input is a **hand-written chart in STARS's own notation**: `tools/stars_prox/ProxHalfDuplex.plantuml`. No converter. |
| `book_check.py` checks the converted chart text against the book | `prox_check.py` checks the chart topology (from-state, to-state, event, by S and E number) **and every hook tag** against `book_tables.md` and `project_rulings.md`. It fails on a missing or unparseable tag or row. It writes the book-reference table and the hook header. |
| one-line book comment above each hook | each hook function carries a **tag**: the book text word for word (typos included), the corrected name and the ruling when the project reads the book differently. Example: `// E59: WT = Carrier_Duration_Only [ruling U10: Carrier_Duration_Only means Carrier_Only_Duration, 211.0-B-6 section 6.2.4.3]`. |
| the table test took its expected results from the chart rows | the table test takes them from an **independent oracle** (`book_model.py`) that reads only `book_tables.md` and `project_rulings.md`. |

## 2. Why B

1. In both options the condition that runs is hand-written (the guard and action bodies). The book words belong next to that code.
2. In option A the converter checked chart text, not code. A tag is checked at the place the code is.
3. One place per fact: topology in the chart, words in the tags, readings and additions in the rulings file, the book in `book_tables.md`.

**Tradeoff:** the diagram is less readable alone. It shows hook names. The condition text is in the tags and in the generated reference table.

## 3. Conditions (all met in the implementation)

1. **Independent oracle.** Expected results come only from `book_tables.md` and `project_rulings.md`. The project additions PA1, PA2 and the choices PC1, PC2 are a separate, cited delta.
2. **Rulings file.** `docs/plans/prox_half_duplex/project_rulings.md` holds PA1, PA2, PC1 (S50 guard order), PC2 (E63 Y==0), the unclear-text rulings U1 to U12 (for example E38 leaves Y unchanged), and the name corrections N1 to N8. Each cites its source (CONFORMANCE ids C8, C9, C10, the plan files, the room decision). Nothing is skipped silently. A test asserts that every behavior ruling is exercised by a case, and the checker asserts that every other ruling is cited in a tag.
3. **Tags quote the book exactly,** including `Carrier_Duration_Only` and `Tail_Duration`, plus the corrected name (`Carrier_Only_Duration`, `Tail_Idle_Duration`, 211.0-B-6 section 6.2.4) and the ruling. The code uses the real parameter names.
4. **One small script** replaces `convert.py`: `tools/stars_prox/prox_check.py`.
5. **Kept:** `parseAll=True` (patch 03), the generated row-count check, every book row exactly once including E47 (its E number is in the hook `E47_no_effect`), E61 and E69.
6. **Negative tests:** a wrong target, a wrong tag text, a missing tag, and 38 more (41 in all).
7. **235.1 re-pointing:** a future one-step old-to-new S and E mapping table, applied to names, tags and the reference table. Planned in the approach doc, section 14. Not built.
8. **`convert.py` is retired, not lost.** It is in git history (last at commit `11897a80`, with `book_check.py` and `test_book_check.py`). The commit that switches to the hand-written chart removes them and says so.

## 4. Consequences seen

- The table test has 79,488 cases (it was 82,944). The old table kept a misspelled timer name, `Tail_Duration`, as a trigger of its own. The oracle uses `Tail_Idle_Duration`, so the two merge: 18 leaves, 23 triggers, 192 assignments.
- The oracle agrees with the old chart-derived expectations on 79,296 of the shared cases and differs on 192, all of them the renamed E57 trigger.
- Unpatched-STARS comparison, re-run on the oracle: pristine STARS does not compile (15 duplicate case labels); upstream false-guard behavior gives 144 mismatching cases and 768 return-class mismatches; the repository build gives 0 and 0. Details in the approach doc, section 12.1.
- Readings N4 to N8 in the rulings file were derived by the agent when it rebuilt the oracle. They are marked open for Duke.
