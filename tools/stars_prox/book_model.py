#!/usr/bin/env python3
"""The independent oracle of the Prox half-duplex machine (item 3, Council decision B, 2026-11-28).

Inputs, and nothing else:
  tools/stars_prox/spec/book_tables.md      the book rows of 211.0-B-6 Tables 6-10, 6-11, 6-12, with the book's own wording
  tools/stars_prox/spec/project_rulings.md  every project reading, addition and choice, each with its source
  tools/stars_prox/spec/project_rulings_2026-11-28_duke_addendum.md  the dated addendum (new rulings, amendments)
  tools/stars_prox/spec/project_rulings_2026-11-28_hailing_default.md  the second dated addendum (HC1)
  tools/stars_prox/spec/project_rulings_2026-11-28_token_pass_limit.md  the third dated addendum (PA4)

It never reads the chart, rows.json or any guard or action code. Everything the project adds to the plain book words
is looked up in project_rulings.md through ruling_used(), which stops with an error if the (ruling, row) pair is not
listed there. Used by prox_check.py (chart and tag checks) and harness/gen_harness.py (the 79,488-case table).

The model: a row has a from-state list (leaf rows) or none (root rows), a trigger signal, a condition (an AND of atoms
over X, Y, NEED_PLCW, Carrier Lock, Role and, for root rows, the state), a result state, a result assignment, and the
action pieces. The book lists the effects of a row as a SET (rule 3.D). A piece is one printed effect.
"""
import itertools
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
PLAN_DIR = os.path.join(REPO, "tools", "stars_prox", "spec")
BOOK_MD = os.path.join(PLAN_DIR, "book_tables.md")
RULINGS_MD = os.path.join(PLAN_DIR, "project_rulings.md")
RULINGS_ADDENDUM_MD = os.path.join(PLAN_DIR, "project_rulings_2026-11-28_duke_addendum.md")
RULINGS_HAILING_MD = os.path.join(PLAN_DIR, "project_rulings_2026-11-28_hailing_default.md")
RULINGS_TOKEN_MD = os.path.join(PLAN_DIR, "project_rulings_2026-11-28_token_pass_limit.md")
RULINGS_STEP3_MD = os.path.join(PLAN_DIR, "project_rulings_2026-12-09_step3_reconnect.md")
RULINGS_MDS = [RULINGS_MD, RULINGS_ADDENDUM_MD, RULINGS_HAILING_MD, RULINGS_TOKEN_MD, RULINGS_STEP3_MD]  # read in this order; the plans folder freezes on commit, so changes are new dated files

# A ruling that is still listed in a dated rulings file but that the model no longer applies. Its row (rulings table) and
# its pieces (added-actions table) are dropped as the files are loaded, so the oracle neither requires the piece nor
# reports the ruling as unused. The dated file is not edited; the reason is here.
#   PA7: the hail started a new COP-P session (E30 added FARM-P RE0 and FOP-P SE0 Initialize). The book does not ban a COP-P
#   reset on hail, but Table 6-10 E30 lists no COP-P action. The project treats the hail as a reconnection under 211.0-B-6
#   7.2.3.3 note 1, so SE0 and RE0 (7.3.1) do not run, and the counters re-align through the W6b resync (SE3, SE4, SET V(R)).
RETIRED_RULINGS = ("PA7",)

VARS = ("X", "Y", "N", "C", "K")  # X, Y, NEED_PLCW, Carrier Lock (CARRIER_ACQUIRED), K = caller
VAR_WORD = {"X": "X", "Y": "Y", "N": "NEED_PLCW", "C": "Carrier Lock", "K": "Role"}
DOMAIN = {"X": range(6), "Y": range(4), "N": range(2), "C": range(2), "K": range(2)}  # 6*4*2*2*2 = 192 assignments


def norm(s):
    return re.sub(r"\s+", " ", s).strip()


def fail(msg):
    raise SystemExit("ORACLE: " + msg)


# ------------------------------------------------------------------------------------------------ markdown tables
def md_tables(path):
    """heading -> list of rows (list of cells). Header and separator rows are dropped. An escaped pipe stays one cell."""
    out, head, hdr = {}, None, False
    for raw in open(path, encoding="utf-8").read().split("\n"):
        m = re.match(r"##+ (.*)$", raw)
        if m:
            head, hdr = m.group(1).strip(), False
            continue
        if head is None or not raw.startswith("|"):
            hdr = False
            continue
        cells = [c.replace("\\|", "|").strip() for c in re.split(r"(?<!\\)\|", raw.strip()[1:-1])]
        if not hdr:
            hdr = True  # the header row
            continue
        if all(re.fullmatch(r":?-+:?", c) for c in cells):
            continue
        out.setdefault(head, []).append(cells)
    return out


# ------------------------------------------------------------------------------------------------ conditions
class Atom:
    """var in vals (or not in). src = the printed text this atom was read from (for tag checks)."""

    def __init__(self, var, vals, neg, src):
        self.var, self.vals, self.neg, self.srcs = var, frozenset(vals), neg, [src]

    def key(self):
        return (self.var, self.vals, self.neg)

    def holds(self, v, cur):
        x = cur if self.var == "S" else v[self.var]
        return (x in self.vals) != self.neg

    def text(self):
        if self.var == "S":
            return "State %s %s" % ("≠" if self.neg else "=", "/".join(sorted(self.vals)))
        w = VAR_WORD[self.var]
        if self.var in "XY":
            return "%s %s %s" % (w, "≠" if self.neg else "=", "/".join(map(str, sorted(self.vals))))
        return "%s %s %s" % (w, "≠" if self.neg else "=", "/".join(map(str, sorted(self.vals))))


def parse_cond(text, srcname=None):
    """Book words (and the project words, see project_rulings.md) -> list of Atom. Unknown text is ignored here: the
    caller decides which cells are conditions. Repeats (the start cell repeats the event cell) are merged."""
    t, atoms = text, []

    def add(var, vals, neg, src):
        a = Atom(var, vals, neg, norm(src))
        for b in atoms:
            if b.key() == a.key():
                b.srcs.append(a.srcs[0])
                return
        atoms.append(a)

    for m in re.finditer(r"\b([XY])\s*=\s*(\d)\s*\.OR\.\s*\1\s*=\s*(\d)", t):
        add(m.group(1), {int(m.group(2)), int(m.group(3))}, False, m.group(0))
    t = re.sub(r"\b([XY])\s*=\s*(\d)\s*\.OR\.\s*\1\s*=\s*(\d)", " ", t)
    for m in re.finditer(r"\b([XY])\s*(=|≠|!=)\s*(\d)", t):
        add(m.group(1), {int(m.group(3))}, m.group(2) != "=", m.group(0))
    for m in re.finditer(r"NEED_PLCW is (true|false)", t):
        add("N", {1 if m.group(1) == "true" else 0}, False, m.group(0))
    for m in re.finditer(r"Carrier Lock = (true|false)", t):
        add("C", {1 if m.group(1) == "true" else 0}, False, m.group(0))
    for m in re.finditer(r"Role = (caller|responder)", t):
        add("K", {1 if m.group(1) == "caller" else 0}, False, m.group(0))
    for m in re.finditer(r"State (=|≠) (S\d+)", t):
        add("S", {m.group(2)}, m.group(1) != "=", m.group(0))
    return atoms


# ------------------------------------------------------------------------------------------------ triggers
# The one place where the book's event wording meets the signal names of the code (the chart's triggers).
TRIGGERS = [
    (r"^Local Directive . SET MODE connecting-L", "LOCAL_SET_MODE_connecting_L"),
    (r"^Local Directive . SET MODE connecting-T", "LOCAL_SET_MODE_connecting_T"),
    (r"^Hail Received", "HAIL_RECEIVED"),
    (r"WT\s*=\s*1\s+(\w+)\s+Timeout", "WT_TIMEOUT_%s"),
    (r"^Output FIFO", "OUTPUT_FIFO_EMPTY"),
    (r"^Valid Transfer Frame Received", "VALID_FRAME"),
    (r"^Receive Valid [Ff]rame", "VALID_FRAME"),
    (r"^No Frames Pending", "NO_FRAMES_PENDING"),
    (r"^Carrier Lock = true", "CARRIER_LOCK_TRUE"),
    (r"^Receive Token", "RECEIVE_TOKEN_SET_CONTROL_PARAMETERS"),
    (r"^Token Pass attempts exceeded", "TOKEN_PASS_ATTEMPTS_EXCEEDED_Maximum_Failed_Token_Passes"),
    (r"^Responder.s CARRIER_LOSS_TIMER expires", "CARRIER_LOSS_TIMER_EXPIRES"),
    (r"^Receive Local COMM_CHANGE", "LOCAL_COMM_CHANGE"),
    (r"^Receive COMM_CHANGE", "RECEIVE_COMM_CHANGE"),
    (r"^Receive LNMD", "RECEIVE_LNMD"),
    (r"^Receive RNMD", "RECEIVE_RNMD"),
    (r"^Receive a Local SET MODE Inactive", "LOCAL_SET_MODE_INACTIVE"),
    (r"^Comm_Change_Lifetime expires", "COMM_CHANGE_LIFETIME_EXPIRES"),
]


# ------------------------------------------------------------------------------------------------ the model
PIECE_SPLIT = re.compile(r";\s*|,\s*(?=Set )")
ASSIGN_PIECE = [(re.compile(r"^Set (X|Y) = (\d)$"), "XY"), (re.compile(r"^(X|Y)=(\d)$"), "XY"),
                (re.compile(r"^Set NEED_PLCW = (true|false)$"), "N")]


def piece_assign(p):
    """(var, value) if the piece assigns X, Y or NEED_PLCW, else None."""
    for rx, kind in ASSIGN_PIECE:
        m = rx.match(p)
        if m:
            if kind == "N":
                return ("N", 1 if m.group(1) == "true" else 0)
            return (m.group(1), int(m.group(2)))
    return None


class Row:
    pass


class Model:
    def __init__(self, book_md=BOOK_MD, rulings_md=None):
        rulings_md = RULINGS_MDS if rulings_md is None else rulings_md
        self.book_md = book_md
        self.rulings_mds = [rulings_md] if isinstance(rulings_md, str) else list(rulings_md)
        self.used = {}  # ruling id -> set of rows it was applied to while the model was built
        self._load_rulings()
        self._load_book()
        self._build_rows()
        self._check_structure()

    # ---- rulings
    def _load_rulings(self):
        T, amendments, removals = {}, [], []
        for i, path in enumerate(self.rulings_mds):
            part = md_tables(path)
            dup = [r[0] for r in part.get("Rulings", []) if i and r[0] in {x[0] for x in T.get("Rulings", [])}]
            if dup:
                fail("%s: the ruling id %s already exists" % (os.path.basename(path), ", ".join(dup)))
            amendments += [(os.path.basename(path), a) for a in part.pop("Amendments", [])]
            removals += [(os.path.basename(path), rm) for rm in part.pop("Removals", [])]
            for head, rows in part.items():
                T.setdefault(head, []).extend(rows)
        self.rulings = {}
        for r in T["Rulings"]:
            self.rulings[r[0]] = dict(id=r[0], source=r[1], rows=[x.strip() for x in r[2].split(",")], kind=r[3], text=r[4])
        for fname, (rid, field, was, now) in amendments:
            rl = self.rulings.get(rid)
            if rl is None:
                fail("%s: amendment of unknown ruling %s" % (fname, rid))
            if field == "Source":
                if rl["source"] != was:
                    fail("%s: amendment of %s Source: it is %r, not %r" % (fname, rid, rl["source"], was))
                rl["source"] = now
            elif field == "Applies to":
                if ", ".join(rl["rows"]) != was:
                    fail("%s: amendment of %s Applies to: it is %r, not %r" % (fname, rid, ", ".join(rl["rows"]), was))
                rl["rows"] = [x.strip() for x in now.split(",")]
            else:
                fail("%s: amendment of an unknown field %r" % (fname, field))
        for rid in RETIRED_RULINGS:
            if rid not in self.rulings:
                fail("retired ruling %s is not in any rulings file" % rid)
            del self.rulings[rid]
        T["Project actions added to a book row"] = [r for r in T.get("Project actions added to a book row", [])
                                                    if r[2] not in RETIRED_RULINGS]
        self.scopes = []
        for rid, row, state, cond in T.get("Ruling scopes", []):
            if state not in {"S%d" % n for n in range(100)}:
                fail("ruling scope of %s: %r is not a state" % (rid, state))
            self.scopes.append((rid, row, state, parse_cond(cond)))
        self.comments = [(r[0], r[1], r[2]) for r in T["Comment pieces (printed lines that are not actions)"]]
        self.corrections = {r[0]: (r[1], r[3]) for r in T["Name corrections (printed name, real name)"]}
        self.readings = [dict(rows=[x.strip() for x in r[0].split(",")], cell=r[1], text=r[2], reading=r[3], ruling=r[4])
                         for r in T["Condition readings (a book cell is read in a way that is not its plain words)"]]
        self.no_assign = {r[0]: (r[1], r[3]) for r in T["Result-cell assignments that are not made"]}
        self.citations = [(r[0], r[1], r[2]) for r in T["Citations (a tag of the row must quote this text and cite this ruling)"]]
        self.choices = [dict(id=r[0], row=r[1], kind=r[2], value=r[3]) for r in T["Project choices (conditions added to a book row, and the order of rows)"]]
        self.project_rows = {r[0]: dict(key=r[0], event=r[1], frm=r[2], to=r[3], cond=r[4], ruling=r[5])
                             for r in T["Project rows (rows that are not in Tables 6-10, 6-11, 6-12)"]}
        # A piece added to the printed effects of a book row (N9: E83 adds Y := 0). Read from any rulings file.
        self.added_actions = [(r[0], r[1], r[2]) for r in T.get("Project actions added to a book row", [])]
        self.project_pieces = {}
        for r in T["Project row actions"]:
            self.project_pieces.setdefault(r[0], []).append((r[1], r[2]))
        for fname, (kind, row, value, _reason) in removals:
            if kind == "project_row":
                if row not in self.project_rows:
                    fail("%s: removal of unknown project_row %s" % (fname, row))
                del self.project_rows[row]
                self.project_pieces.pop(row, None)
            elif kind == "project_action":
                pieces = self.project_pieces.get(row, [])
                kept = [x for x in pieces if x[0] != value]
                if len(kept) == len(pieces):
                    fail("%s: removal of unknown project_action %r on %s" % (fname, value, row))
                self.project_pieces[row] = kept
            elif kind == "added_action":
                kept = [x for x in self.added_actions if not (x[0] == row and x[1] == value)]
                if len(kept) == len(self.added_actions):
                    fail("%s: removal of unknown added_action %r on %s" % (fname, value, row))
                self.added_actions = kept
            elif kind == "citation":
                kept = [x for x in self.citations if not (x[1] == row and x[2] == value)]
                if len(kept) == len(self.citations):
                    fail("%s: removal of unknown citation %r on %s" % (fname, value, row))
                self.citations = kept
            else:
                fail("%s: removal of unknown kind %r" % (fname, kind))

    def ruling_used(self, rid, row):
        """Every use of a ruling goes through here. The (ruling, row) pair must be listed in project_rulings.md."""
        r = self.rulings.get(rid)
        if r is None:
            fail("ruling %s is not in project_rulings.md" % rid)
        if row not in r["rows"]:
            fail("ruling %s is applied to row %s, but project_rulings.md lists only %s" % (rid, row, r["rows"]))
        self.used.setdefault(rid, set()).add(row)

    # ---- book
    def _load_book(self):
        T = md_tables(self.book_md)
        self.state_names = {}
        self.state_order = []
        for r in T["States used by these three tables"]:
            self.state_names[r[0]] = (r[1], r[2], r[3])
            self.state_order.append(r[0])
        self.book = {}
        self.book_order = []
        self.repeats = []
        for head in sorted(h for h in T if h.startswith("Table 6-1")):
            tab = head.split(":")[0]
            for c in T[head]:
                m = re.fullmatch(r"(E\d+)( \(repeat\))?", c[0])
                if not m:
                    fail("book row id %r" % c[0])
                d = dict(id=m.group(1), table=tab, event=c[1], frm=c[2], to=c[3], actions=c[4], lines=c[5], page=c[6], notes=c[7])
                if m.group(2):
                    self.repeats.append(d)
                else:
                    self.book[d["id"]] = d
                    self.book_order.append(d["id"])

    # ---- rows
    def _reading(self, rid, cell, text):
        for rd in self.readings:
            if rid in rd["rows"] and rd["cell"] == cell and rd["text"] == norm(text):
                return rd
        return None

    def _trigger(self, event_text, rid):
        t = norm(event_text)
        for rd in self.readings:
            if rid in rd["rows"] and rd["cell"] == "event" and rd["text"] == t and rd["reading"].startswith("trigger "):
                self.ruling_used(rd["ruling"], rid)
                return rd["reading"].split()[1].rstrip(","), None
        for rx, sig in TRIGGERS:
            m = re.search(rx, t)
            if m:
                if "%s" in sig:
                    name = m.group(1)
                    if name in self.corrections:
                        real, rul = self.corrections[name]
                        self.ruling_used(rul, rid)
                        name = real
                    return sig % name, None
                return sig, None
        if t.startswith("Transition to State"):
            return None, "entry"
        fail("no signal for the event text of %s: %r" % (rid, t))

    def _pieces(self, row):
        """Printed effects of the row: (piece list in printed order, comment pieces)."""
        pcs, cmts = [], []
        raw = row["actions"]
        if raw.startswith("(blank"):
            return pcs, cmts
        for line in raw.split("¶"):
            line = re.sub(r"^\s*-\s*", "", line.strip())
            for p in PIECE_SPLIT.split(line):
                p = norm(p).rstrip(",").strip()
                if p:
                    pcs.append(p)
        keep = []
        listed = [c for c in self.comments if c[0] == row["id"]]
        for p in pcs:
            c = [x for x in listed if x[1] == p]
            if c:
                self.ruling_used(c[0][2], row["id"])
                cmts.append((p, c[0][2]))
            else:
                keep.append(p)
        for x in listed:
            if x[1] not in [p for p, _ in cmts]:
                fail("comment piece of %s not found in the book row: %r" % (row["id"], x[1]))
        return keep, cmts

    def _build_rows(self):
        self.rows = []  # in book order, then the project rows
        for rid in self.book_order:
            b = self.book[rid]
            r = Row()
            r.key, r.id, r.book, r.project = rid, rid, b, False
            r.entry_only = False
            r.sig, special = self._trigger(b["event"], rid)
            r.rulings = set()
            # ---- from cell
            frm = norm(b["frm"])
            rd = self._reading(rid, "start", frm)
            r.excl = None
            r.reading_start_text = rd["text"] if rd else None
            if special == "entry":
                if not rd or rd["ruling"] != "U5":
                    fail("E64 start cell has no reading U5")
                self.ruling_used("U5", rid)
                r.level, r.states, r.kind = "entry", ["S50"], "entry"
                cond_text = "Y = 1 .OR. Y = 3"
            elif rd and rd["ruling"] == "U4":
                self.ruling_used("U4", rid)
                r.level, r.states, r.kind = "root", None, "internal"
                cond_text = rd["reading"]
            elif frm.lower() == "any":
                r.level, r.states, r.kind = "root", None, None
                cond_text = ""
            else:
                sts = re.findall(r"S\d+", frm)
                r.level = "leaf" if sts else "root"
                r.states = sts or None
                r.kind = None
                cond_text = frm
            r.frm_srcs = [frm]
            # ---- to cell
            to = norm(b["to"])
            m = re.match(r"^(S\d+)\b", to)
            r.to = m.group(1) if m else None
            if r.kind != "entry":
                if r.to is None:
                    r.kind = "internal"
                elif r.states == [r.to] and r.level == "leaf":
                    if rid not in self.rulings["U12a"]["rows"]:
                        fail("self-transition %s is not ruled internal (U12a)" % rid)
                    self.ruling_used("U12a", rid)
                    r.kind = "internal"
                    r.to = None
                else:
                    r.kind = "external"
            if r.kind == "entry":
                r.to = None
            # ---- condition = event cell conditions + start-cell conditions (+ readings)
            ev = norm(b["event"])
            erd = [x for x in self.readings if rid in x["rows"] and x["cell"] == "event" and x["text"] == ev and x["reading"].startswith("Carrier Lock")]
            if erd:
                self.ruling_used(erd[0]["ruling"], rid)
            atoms = parse_cond("" if r.sig == "CARRIER_LOCK_TRUE" else ev) + parse_cond(cond_text)
            if r.reading_start_text is not None:  # the atoms of a ruled reading are quoted by the book text of the cell
                for a in atoms:
                    if any(a.srcs[0] in cond_text for _ in [0]) and not any(a.srcs[0] in ev for _ in [0]):
                        a.srcs = [r.reading_start_text]
            merged = []
            for a in atoms:
                for b2 in merged:
                    if b2.key() == a.key():
                        b2.srcs += a.srcs
                        break
                else:
                    merged.append(a)
            r.cond_book = merged
            r.overlay = []
            r.cond = list(merged)
            r.reading_start = rd
            self.rows.append(r)
        # ---- project choices: added conditions
        for ch in self.choices:
            if ch["kind"] == "add condition":
                row = next(x for x in self.rows if x.id == ch["row"])
                add = parse_cond(ch["value"])
                for a in add:
                    a.srcs = [norm(ch["value"])]
                row.overlay += add
                row.cond = row.cond + add
                row.rulings.add(ch["id"])
        # ---- pieces and assignments
        for r in self.rows:
            if r.project:
                continue
            b = self.book[r.id]
            keep, cmts = self._pieces(b)
            r.action_pieces, r.comment_pieces = keep, cmts
            assigned = {piece_assign(p) for p in keep if piece_assign(p)}
            res = []
            to_cell = norm(b["to"])
            ev_from = [a for a in r.cond_book if a.var in "XY" and not a.neg and len(a.vals) == 1]
            for m in re.finditer(r"\b([XY])\s*=\s*(\d)\b", to_cell):
                text = norm(m.group(0))
                na = self.no_assign.get(r.id)
                if na and na[0] == to_cell:
                    self.ruling_used(na[1], r.id)
                    if na[1] == "N6" and not any(a.var == m.group(1) and a.vals == {int(m.group(2))} for a in ev_from):
                        fail("N6 claims %s repeats the start cell, but it does not" % r.id)
                    continue
                if (m.group(1), int(m.group(2))) in assigned:
                    continue
                res.append(text)
            if r.id in self.rulings["U3"]["rows"]:
                self.ruling_used("U3", r.id)
            r.result_pieces = res
            r.required = list(keep) + res
            r.assigns = []
            for p in r.required:
                a = piece_assign(p)
                if a:
                    r.assigns.append(a)
        # ---- project actions added to a book row: a required effect like a printed one, and its assignment
        for row_id, piece, rid in self.added_actions:
            row = next((x for x in self.rows if x.id == row_id and not x.project), None)
            if row is None:
                fail("added action of %s: %s is not a book row" % (rid, row_id))
            self.ruling_used(rid, row_id)
            row.required.append(piece)
            a = piece_assign(piece)
            if a:
                row.assigns.append(a)
            row.rulings.add(rid)
        # ---- project rows
        for key, pr in self.project_rows.items():
            r = Row()
            r.key, r.id, r.book, r.project, r.entry_only = key, key, None, True, False
            r.sig, _ = self._trigger(pr["event"], key)
            # From 'any' is a row of the root state; From one or more states (PA4: S50) is a row of those states.
            sts = re.findall(r"S\d+", pr["frm"])
            r.level, r.states, r.excl = ("leaf", sts, None) if sts else ("root", None, None)
            r.to = None if pr["to"] == "no state change" else pr["to"]
            r.kind = "internal" if r.to is None else "external"
            r.cond_book = parse_cond(pr["cond"])
            for a in r.cond_book:
                pass
            r.overlay, r.cond, r.rulings, r.reading_start = [], list(r.cond_book), {pr["ruling"]}, None
            r.frm_srcs = [pr["frm"]]
            r.action_pieces = [p for p, _ in self.project_pieces.get(key, [])]
            r.comment_pieces, r.result_pieces = [], []
            r.required = list(r.action_pieces)
            r.assigns = [piece_assign(p) for p in r.required if piece_assign(p)]
            self.ruling_used(pr["ruling"], key)
            self.rows.append(r)
        # which rulings touch which rows (for the exercise report)
        for rid, row, state, atoms in self.scopes:
            if not atoms:
                fail("ruling scope of %s has a condition the oracle cannot read" % rid)
            self.ruling_used(rid, row)
        scoped = {x[0] for x in self.scopes}  # a scoped ruling counts only when its scope holds (dispatch)
        self.by_row = {}
        for rid, rl in self.rulings.items():
            if rid in scoped:
                continue
            for row in rl["rows"]:
                self.by_row.setdefault(row, set()).add(rid)
        self.row_by_key = {r.key: r for r in self.rows}
        self.sigs = []
        for r in self.rows:
            if r.sig and r.sig not in self.sigs:
                self.sigs.append(r.sig)
        self.leaves = list(self.state_order)

    def _check_structure(self):
        ids = set(self.book_order)
        if "E54" in ids or not {"E53", "E55"} <= ids:
            fail("U8: E54 must be absent and E53, E55 present")
        self.ruling_used("U8", "E53")
        self.ruling_used("U8", "E55")
        e47 = self.book["E47"]
        if len(self.repeats) != 1 or self.repeats[0]["id"] != "E47":
            fail("N7: expected exactly one repeat row, of E47")
        rp = self.repeats[0]
        for k in ("event", "frm", "to"):
            if norm(rp[k]) != norm(e47[k]):
                fail("N7: the repeat of E47 differs in %s" % k)
        self.ruling_used("N7", "E47")
        for rid in self.rulings:
            rl = self.rulings[rid]
            for row in rl["rows"]:
                if not (row in self.book or row in self.project_rows):
                    fail("ruling %s lists unknown row %s" % (rid, row))
        for st in self.state_order:
            pass

    # ---- semantics ----------------------------------------------------------------------------------------------
    def applicable(self, r, cur):
        return r.level == "root" or (r.states is not None and cur in r.states)

    def guard_holds(self, r, v, cur):
        return all(a.holds(v, cur) for a in r.cond)

    def fire(self, r, v, tokens):
        for p in r.required:
            tokens.append((r.key, p))
        for var, val in r.assigns:
            v[var] = val

    def dispatch(self, cur, sig, v, hits=None):
        """-> (state, vars, tokens, class) with class T (state change), H (handled), U (nothing handled).
        hits collects the ids of the rulings the case depended on."""
        v = dict(v)
        tokens = []
        for level in ("leaf", "root"):
            rows = [r for r in self.rows if r.sig == sig and r.level == level and self.applicable(r, cur)]
            fired = []
            for r in rows:
                base = all(a.holds(v, cur) for a in r.cond_book)
                full = self.guard_holds(r, v, cur)
                if base and not full and hits is not None:
                    hits.update(r.rulings)  # the project choice suppressed this row
                if full:
                    fired.append(r)
            if len(fired) > 1:
                order = self.priority(cur, sig)
                fired.sort(key=lambda x: order.index(x.key) if x.key in order else 99)
                if len(fired) > 1 and not (fired[0].key in order and fired[1].key not in order):
                    fail("rows %s are all true for %s + %s with %s and no priority ruling" % ([f.key for f in fired], cur, sig, v))
            if fired:
                r = fired[0]
                if hits is not None:
                    hits.update(r.rulings)
                    hits.update(self.by_row.get(r.key, set()))
                    for rid, row, state, atoms in self.scopes:
                        if row == r.key and state == cur and all(a.holds(v, cur) for a in atoms):
                            hits.add(rid)
                self.fire(r, v, tokens)
                if r.kind == "external":
                    cur = r.to
                    if cur == "S50":
                        for e in self.rows:
                            if e.level == "entry" and e.states == [cur]:
                                if self.guard_holds(e, v, cur):
                                    if hits is not None:
                                        hits.update(self.by_row.get(e.key, set()))
                                        hits.update(e.rulings)
                                    self.fire(e, v, tokens)
                return cur, v, tokens, ("T" if r.kind == "external" else "H")
        return cur, v, tokens, "U"

    def priority(self, cur, sig):
        for ch in self.choices:
            if ch["kind"] == "priority" and ch["row"].startswith(cur + " ") and ch["row"].endswith("No Frames Pending") and sig == "NO_FRAMES_PENDING":
                self.ruling_used(ch["id"], "E39")
                return [x.strip() for x in ch["value"].split(",")]
        return []

    def leaf_class(self, cur, sig, v):
        """What the leaf handler itself returns: S (event not handled here, goes to the superstate), U (all its guards
        false), H (internal row ran), T (transition)."""
        cand = [r for r in self.rows if r.sig == sig and r.level == "leaf" and self.applicable(r, cur)]
        if not cand:
            return "S"
        fired = [r for r in cand if self.guard_holds(r, v, cur)]
        if fired:
            return "T" if fired[0].kind == "external" else "H"
        return "U" if all(r.cond for r in cand) else "H"

    def all_vars(self):
        for t in itertools.product(*(DOMAIN[k] for k in VARS)):
            yield dict(zip(VARS, t))


def cexpr(r, cur_expr="cur"):
    """The row's whole condition as a C expression over the harness variables (used for the C test harness only)."""
    parts = []
    for a in r.cond:
        if a.var == "S":
            e = " || ".join("%s == PROX_HALFDUPLEX_%s" % (cur_expr, "@@" + s + "@@") for s in sorted(a.vals))
        else:
            name = {"X": "self->X", "Y": "self->Y", "N": "self->NEED_PLCW", "C": "self->CarrierLock", "K": "self->CALLER"}[a.var]
            e = " || ".join("%s == %d" % (name, x) for x in sorted(a.vals))
        parts.append(("!(%s)" if a.neg else "(%s)") % e)
    return " && ".join(parts) if parts else "1"


if __name__ == "__main__":
    m = Model()
    for r in m.rows:
        print("%-8s %-6s %-6s sig=%-45s from=%s to=%s cond=[%s] req=%s" % (
            r.key, r.level, r.kind, r.sig, r.states, r.to, " & ".join(a.text() for a in r.cond), r.required))
    print("rows", len(m.rows), "sigs", len(m.sigs))