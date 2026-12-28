#!/usr/bin/env python3
"""Build an optional Tier 2 local CCSDS Omnibus SQLite FTS5 index outside Git.

Indexes any locally downloaded non-Silver, non-Yellow CCSDS PDFs placed under
`tools_external/ccsds_omnibus/pdfs/` (gitignored) into
`tools_external/ccsds_omnibus/omnibus.sqlite` using the exact same SQLite FTS5
schema as the Tier 1 Navigator (`standard_store.py`).

Query both Tier 1 and Tier 2 seamlessly:
  python starcom/standards/ccsds/navigator/query_ccsds.py --omnibus --search "..."
"""
import argparse
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
NAV_DIR = os.path.join(HERE, "navigator")
sys.path.insert(0, NAV_DIR)

import build_navigator  # noqa: E402
import standard_store  # noqa: E402

COLOR_BY_LETTER = {
    "B": ("blue", "Recommended Standard", True, False, ""),
    "M": ("magenta", "Recommended Practice", True, False, ""),
    "O": ("orange", "Experimental Specification", True, False, ""),
    "G": ("green", "Informational Report", False, False, "[informative]"),
    "R": ("red", "Draft Recommended Standard (Red Book)", False, True, "[draft]"),
    "P": ("pink", "Draft Recommended Standard (Pink Book)", False, True, "[draft]"),
    "W": ("white", "Working Draft (White Book)", False, True, "[draft]"),
}
EXCLUDED_LETTERS = {"S", "Y"}  # Never index Silver (obsolete) or Yellow (admin)

RE_BOOK_FILE = re.compile(r"(\d{3})[x.](\d)-?([BMOGRPWYS])-?(\d+(?:\.\d+)?)", re.I)


def infer_meta_from_filename(rel_path):
    """Infer CCSDS book ID and color metadata from a PDF filename; skip Silver/Yellow."""
    base = os.path.basename(rel_path)
    m = RE_BOOK_FILE.search(base)
    if not m:
        return None
    letter = m.group(3).upper()
    if letter in EXCLUDED_LETTERS or "-S" in base.upper():
        return None
    if letter not in COLOR_BY_LETTER:
        return None
    color, category, normative, draft, ctag = COLOR_BY_LETTER[letter]
    bid = f"{m.group(1)}.{m.group(2)}-{letter}-{m.group(4)}"
    return {
        "id": bid,
        "path": rel_path.replace("\\", "/"),
        "color": color,
        "category": category,
        "normative": normative,
        "draft": draft,
        "obsolete": False,
        "citation_tag": ctag,
        "core_stack": False,
    }


def build_omnibus(pdf_dir, out_db):
    """Parse all non-Silver, non-Yellow CCSDS PDFs under pdf_dir into out_db."""
    if not os.path.isdir(pdf_dir):
        print(f"ERROR: omnibus PDF directory does not exist: {pdf_dir}", file=sys.stderr)
        return 1

    books = []
    skipped = []
    for dp, _, fns in os.walk(pdf_dir):
        for fn in sorted(fns):
            if not fn.lower().endswith(".pdf"):
                continue
            full = os.path.join(dp, fn)
            rel = os.path.relpath(full, pdf_dir).replace("\\", "/")
            meta = infer_meta_from_filename(rel)
            if not meta:
                skipped.append(rel)
                continue
            try:
                bk, _ = build_navigator.assemble_book(meta["id"], full, meta)
                books.append(bk)
                print(f"  indexed {meta['id']:12s} [{meta['color']:7s}] clauses={len(bk['clauses'])}")
            except Exception as exc:
                print(f"  WARN: failed to parse {rel}: {exc}", file=sys.stderr)

    if not books:
        print(f"No non-Silver/non-Yellow CCSDS PDFs found in {pdf_dir} (skipped {len(skipped)}).")
        return 0

    books.sort(key=lambda b: b["id"])
    standard = {
        "generator": "build_omnibus.py",
        "books": books,
        "note": "Local Tier 2 non-Silver, non-Yellow CCSDS omnibus (gitignored).",
    }
    standard_store.write_standard_sqlite(out_db, standard)
    sz_mb = os.path.getsize(out_db) / (1024 * 1024)
    print(f"OK: wrote {len(books)} omnibus books to {out_db} ({sz_mb:.2f} MiB; skipped {len(skipped)})")
    return 0


def main():
    default_root = os.path.join(REPO_ROOT, "tools_external", "ccsds_omnibus")
    ap = argparse.ArgumentParser(description="Build Tier 2 local CCSDS omnibus SQLite FTS5 store.")
    ap.add_argument("--pdf-dir", default=os.path.join(default_root, "pdfs"))
    ap.add_argument("--out-db", default=os.path.join(default_root, "omnibus.sqlite"))
    args = ap.parse_args()
    return build_omnibus(args.pdf_dir, args.out_db)


if __name__ == "__main__":
    sys.exit(main())
