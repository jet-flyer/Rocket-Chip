# tools/stars_prox: STARS code generation for the Prox half-duplex machine

Approach, identity, verification, standards handling, limits and upstream findings: `docs/tools/STARS_CODEGEN_APPROACH.md`.
Requirement (NPR 7150.2D SWE-146): `standards/AUTO_GENERATED_SOURCE.md`.

```
python tools/stars_prox/regenerate.py          # regenerate and write the committed generated files
python tools/stars_prox/regenerate.py --check  # regenerate into a scratch folder, compare, write nothing
python tools/stars_prox/check_committed.py     # no STARS needed: committed files match the record (ctest)
python tools/stars_prox/book_check.py tools/stars_prox/generated/rows.json docs/plans/prox_half_duplex/book_tables.md
python tools/stars_prox/test_book_check.py     # negative tests of the book check
python tools/stars_prox/evidence/false_guard_experiment.py   # by hand: unpatched-STARS comparison (needs network, a C compiler)
```

`regenerate.py` needs Python 3.13, git and network (it builds a venv from `requirements.txt` with hashes and clones STARS at the pin in `STARS_PIN.txt`). STARS is fetched, not vendored (Apache-2.0).

| File | What |
|---|---|
| `STARS_PIN.txt`, `requirements.txt`, `make_pins.py` | STARS commit and license note; hashed Python packages |
| `patches/01..03` | the three STARS patches (false guard, guarded internal, parseAll) |
| `convert.py` | book chart + `book_tables.md` -> STARS input, `rows.json`, hook prototypes, traceability table |
| `book_check.py`, `test_book_check.py` | every book row, from/to/X/Y, with 15 negative tests |
| `regenerate.py`, `check_committed.py` | the one script; the ctest file check |
| `harness/` | table test data (`gen_harness.py`) and the mutant (`mutate_prox.py`) |
| `probes/` | order probe chart, parser self-test charts |
| `evidence/` | the unpatched-STARS comparison |
| `generated/` | `Prox.plantuml`, `rows.json`, `GENERATION_RECORD.json` (committed, never hand-edited) |

Generated C goes to `src/starcom_adapt/prox_gen/`, the order probe machine to `test/stars_prox/gen/`. The Starcom core does not include any generated file.
