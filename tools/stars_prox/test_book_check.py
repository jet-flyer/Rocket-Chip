#!/usr/bin/env python3
"""Negative tests for book_check.py. Runs the check on the committed rows.json (must pass), then on copies with one
deliberate error each (every one must fail, and the message must name the row).

  python tools/stars_prox/test_book_check.py [rows.json book_tables.md]      (ctest: stars_prox_book_check_negative)"""
import copy
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import book_check  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def main():
    rows = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "generated", "rows.json")
    book = sys.argv[2] if len(sys.argv) > 2 else os.path.join(REPO, "docs/plans/prox_half_duplex/book_tables.md")
    base = json.load(open(rows, encoding="utf-8"))
    problems, _, _ = book_check.check(rows, book)
    if problems:
        print("committed rows.json does not pass the book check:\n  " + "\n  ".join(problems))
        return 1

    def find(d, rid, src=None):
        return next(r for r in d["rows"] if r["id"] == rid and (src is None or r["src"] == src))

    def drop(d):
        d["rows"].remove(find(d, "E43"))

    def dup(d):
        d["rows"].append(copy.deepcopy(find(d, "E43")))

    def wrong_target(d):
        find(d, "E55")["dst"] = "S55"  # book: S50 -> S54

    def wrong_target_two_state_row(d):
        find(d, "E49", "S61")["dst"] = "S50"  # book: S60/S61 -> S51

    def wrong_from(d):
        find(d, "E42")["src"] = "S58"  # book: S56 -> S58

    def wrong_y(d):
        find(d, "E43")["guard"] = "Y!=1"  # book: Y != 2

    def lost_y(d):
        find(d, "E66")["guard"] = None  # book: S56 Y=2 (result S58 Y=2)

    def wrong_x(d):
        find(d, "E53")["guard"] = "X==2"  # book: X = 1

    def result_not_set(d):
        find(d, "E68")["effects"] = [e for e in find(d, "E68")["effects"] if e != "Y:=0"]  # book: result Y=0

    def lost_row_e47(d):
        d["rows"].remove(find(d, "E47"))

    def lost_row_e61(d):
        d["rows"].remove(find(d, "E61"))

    def lost_row_e69(d):
        d["rows"].remove(find(d, "E69", "S61"))

    def lost_pa2(d):
        d["rows"].remove(find(d, "PA2"))

    def internal_drawn_external(d):
        r = find(d, "E53")
        r["kind"], r["dst"] = "external", "S50"

    def extra_guard(d):
        find(d, "E42")["guard"] = "Y==0 && X==0"  # an X condition the book does not give

    cases = [("E43", drop), ("E43", dup), ("E55", wrong_target), ("E49", wrong_target_two_state_row), ("E42", wrong_from),
             ("E43", wrong_y), ("E66", lost_y), ("E53", wrong_x), ("E68", result_not_set), ("E47", lost_row_e47),
             ("E61", lost_row_e61), ("E69", lost_row_e69), ("PA2", lost_pa2), ("E53", internal_drawn_external),
             ("E42", extra_guard)]
    bad = 0
    tmp = rows + ".negtest.json"
    for rid, mut in cases:
        d = copy.deepcopy(base)
        mut(d)
        json.dump(d, open(tmp, "w", encoding="utf-8"))
        probs, _, _ = book_check.check(tmp, book)
        named = any(p.startswith(rid) for p in probs)
        print("%-4s %-28s %s" % (rid, mut.__name__, "caught" if probs and named else "NOT CAUGHT"))
        bad += not (probs and named)
    os.remove(tmp)
    if bad:
        print("%d mutation(s) were not caught" % bad)
        return 1
    print("book check negative tests ok: %d deliberate errors, all caught" % len(cases))
    return 0


if __name__ == "__main__":
    sys.exit(main())
