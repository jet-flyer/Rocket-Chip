# tools/stars_prox: STARS code generation for the Prox half-duplex machine

Approach, identity, verification, standards handling, limits and upstream findings: `docs/tools/STARS_CODEGEN_APPROACH.md`.
Requirement (NPR 7150.2D SWE-146): `standards/AUTO_GENERATED_SOURCE.md`.

```
python tools/stars_prox/regenerate.py          # regenerate and write the committed generated files
python tools/stars_prox/regenerate.py --check  # regenerate into a scratch folder, compare, write nothing
python tools/stars_prox/check_committed.py     # no STARS needed: committed files match the record (ctest)
python tools/stars_prox/prox_check.py          # chart + hook tags against book_tables.md and project_rulings.md
python tools/stars_prox/test_prox_check.py     # 50 negative tests of the check
python tools/stars_prox/evidence/false_guard_experiment.py   # by hand: unpatched-STARS comparison (needs network, a C compiler)
```

`regenerate.py` needs Python 3.13, git and network (it builds a venv from `requirements.txt` with hashes and clones STARS at the pin in `STARS_PIN.txt`). STARS is fetched, not vendored (Apache-2.0).

| File | What |
|---|---|
| `STARS_PIN.txt`, `requirements.txt`, `make_pins.py` | STARS commit and license note; hashed Python packages |
| `patches/01..03` | the three STARS patches (false guard, guarded internal, parseAll) |
| `ProxHalfDuplex.plantuml` | the **hand-written STARS chart** (the STARS input; decision B) |
| `prox_check.py`, `test_prox_check.py` | chart topology by S and E number, every hook tag against the book words, rulings accounting; writes `rows.json`, hook header and reference table; 41 negative tests |
| `book_model.py` | the independent oracle: reads only `book_tables.md`, `project_rulings.md` and its three dated addenda |
| `regenerate.py`, `check_committed.py` | the one script; the ctest file check |
| `harness/` | table test data from the oracle (`gen_harness.py`) and the mutant (`mutate_prox.py`) |
| `probes/` | order probe chart, parser self-test charts |
| `evidence/` | the unpatched-STARS comparison |
| `experiments/choice_points.py` | by hand: the chart rewritten as STARS choice pseudostates, run through pristine and patched STARS against the oracle (approach doc, 12.4) |
| `generated/` | `rows.json`, `GENERATION_RECORD.json` (committed, never hand-edited) |

Generated C goes to `src/starcom_adapt/prox_gen/`, the order probe machine to `test/stars_prox/gen/`. The Starcom core does not include any generated file.

`convert.py`, `book_check.py` and `test_book_check.py` (the first version, option A) were retired by the Council's B decision on 2026-11-28. They stay in git history (last at `11897a80`).
