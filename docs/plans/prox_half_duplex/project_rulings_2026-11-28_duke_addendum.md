# Project rulings, addendum 2026-11-28 (Duke's review)

Written 2026-11-28 (America/Chicago), after `project_rulings.md` was committed. That file is under `docs/plans/`, which freezes on commit (`PROTECTED_FILES.md`), so it is not edited. This file is its **dated addendum**. The oracle (`tools/stars_prox/book_model.py`) reads both files, in this order: `project_rulings.md`, then this file. Same table grammar as `project_rulings.md`. What is new here:

- **`Rulings`**: new rulings, appended. An id that already exists is an error.
- **`Amendments`**: a change to one field of an existing ruling. `Was` must equal the current value, word for word, or the oracle stops with an error. Nothing is overwritten silently.
- **`Ruling scopes`**: the state and condition in which a behavior ruling decides a result, for a ruling that is not a row of its own. A case counts as exercising the ruling only when the listed row fires in that state under that condition.
- `Citations (a tag of the row must quote this text and cite this ruling)`: appended to the base file's citations.

Source: Duke, review in the room, 2026-11-28 (the reply to the agent's open readings N4 to N8 and to the S56 question).

## Rulings

| Id | Source | Applies to | Kind | Ruling |
|---|---|---|---|---|
| PA3 | Duke, 2026-11-28 (room) | PA2 | behavior | Project ruling for the S56 gap, extending PA2: a local COMM_CHANGE in S56 with Y = 2 (S56 reached by E65 from S50) gets the same 'change in progress' refusal as in S50. It is not held. This is a project ruling, not a book row. In S56 with Y = 0 (reached by E39), the book row E62 applies and the adapter holds the press until S56 ends (CONFORMANCE: 'Local COMM_CHANGE pressed in S56'); that stays. |

## Amendments

| Id | Field | Was | Now |
|---|---|---|---|
| N4 | Source | agent, accepted in the D-STATES chart, open for Duke | Duke, 2026-11-28 |
| N5 | Source | agent, accepted in the D-STATES chart, open for Duke | Duke, 2026-11-28 |
| N6 | Source | agent, accepted in the D-STATES chart, open for Duke | Duke, 2026-11-28 |
| N7 | Source | agent, accepted in the D-STATES chart, open for Duke | Duke, 2026-11-28 |
| N8 | Source | agent, accepted in the D-STATES chart, open for Duke | Duke, 2026-11-28 |
| U3 | Applies to | E38, E51, E52, E53, E55, E56, E58, E59, E60, E62, E63, E64, E66, E67, E68 | E38, E51, E52, E53, E55, E56, E58, E59, E60, E62, E63, E64, E67, E68 |

N4 to N8 are confirmed by Duke on 2026-11-28 (no longer open). E66 leaves the list of U3 because N6 says E66 makes no assignment: the result cell 'S58 Y=2' repeats the start cell, so U3's rule (a result-cell value is an assignment) does not apply to it.

## Ruling scopes

| Ruling | Row | State | Condition |
|---|---|---|---|
| PA3 | PA2 | S56 | Y = 2 |

## Citations (a tag of the row must quote this text and cite this ruling)

| Ruling | Row | Quoted text |
|---|---|---|
| PA3 | PA2 | Y ≠ 0 |
