#!/usr/bin/env python3
"""Verify the local CCSDS multi-color PDF shelf against shelf.json."""
import argparse
import datetime
import hashlib
import json
import os
import sys
import urllib.error
import urllib.request

try:
    import pymupdf
except ImportError:
    import fitz as pymupdf

HERE = os.path.dirname(os.path.abspath(__file__))

NORMATIVE_COLORS = {"blue", "magenta", "orange"}
INFORMATIVE_COLORS = {"green", "yellow"}
DRAFT_COLORS = {"red", "pink", "white"}
VALID_COLORS = NORMATIVE_COLORS | INFORMATIVE_COLORS | DRAFT_COLORS | {"silver"}


def sha256_file(path):
    """Return the hex SHA-256 digest of path."""
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        while True:
            chunk = fh.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def verify_shelf(shelf_dir=HERE, max_age_days=200, strict_age=False, check_urls=False):
    """Run offline (and optional URL HEAD) checks over shelf.json and return (errors, warnings, books)."""
    shelf_path = os.path.join(shelf_dir, "shelf.json")
    errors = []
    warnings = []
    if not os.path.isfile(shelf_path):
        return [f"Missing manifest: {shelf_path}"], [], []

    with open(shelf_path, "r", encoding="utf-8") as fh:
        manifest = json.load(fh)

    books = manifest.get("books", [])
    if not books:
        errors.append("shelf.json contains zero books")
        return errors, warnings, []

    seen_ids = set()
    listed_paths = set()
    today = datetime.date.today()

    for b in books:
        bid = b.get("id", "<missing>")
        rel = b.get("path", "")
        if bid in seen_ids:
            errors.append(f"{bid}: duplicate book id in shelf.json")
        seen_ids.add(bid)

        norm_rel = rel.replace("\\", "/")
        listed_paths.add(norm_rel)
        full = os.path.join(shelf_dir, *norm_rel.split("/"))
        if not os.path.isfile(full):
            errors.append(f"{bid}: missing PDF {norm_rel}")
            continue

        size = os.path.getsize(full)
        if size <= 50_000:
            errors.append(f"{bid}: undersize PDF ({size} bytes)")
        with open(full, "rb") as fh:
            magic = fh.read(4)
        if magic != b"%PDF":
            errors.append(f"{bid}: bad PDF header {magic!r}")
        digest = sha256_file(full)
        if digest != b.get("sha256"):
            errors.append(f"{bid}: sha256 mismatch (got {digest}, expected {b.get('sha256')})")

        try:
            doc = pymupdf.open(full)
            npages = len(doc)
            doc.close()
            if npages != b.get("pages"):
                errors.append(f"{bid}: page count {npages} != expected {b.get('pages')}")
        except Exception as exc:
            errors.append(f"{bid}: PyMuPDF failed to open {norm_rel}: {exc}")

        color = b.get("color")
        if color not in VALID_COLORS:
            errors.append(f"{bid}: invalid CCSDS color {color!r}")
        elif color == "silver" or b.get("obsolete"):
            errors.append(f"{bid}: obsolete Silver book on active shelf")
        elif color in NORMATIVE_COLORS:
            if not b.get("normative") or b.get("draft"):
                errors.append(f"{bid}: {color} book must have normative=true, draft=false")
        elif color in INFORMATIVE_COLORS:
            if b.get("normative") or b.get("draft"):
                errors.append(f"{bid}: {color} book must have normative=false, draft=false")
        elif color in DRAFT_COLORS:
            if b.get("normative") or not b.get("draft"):
                errors.append(f"{bid}: {color} book must have normative=false, draft=true")
            if "[draft]" not in b.get("citation_tag", ""):
                errors.append(f"{bid}: draft book missing [draft] citation_tag")

        lv = b.get("last_verified")
        try:
            lv_date = datetime.date.fromisoformat(lv)
            age = (today - lv_date).days
            if age > max_age_days:
                msg = f"{bid}: last_verified {lv} is {age} days old (> {max_age_days})"
                (errors if strict_age else warnings).append(msg)
        except Exception:
            errors.append(f"{bid}: invalid last_verified date {lv!r}")

        if check_urls:
            url = b.get("canonical_url", "")
            if not url:
                errors.append(f"{bid}: missing canonical_url")
                continue
            req = urllib.request.Request(url, method="HEAD", headers={"User-Agent": "RocketChip-CCSDS-Shelf/1.0"})
            try:
                with urllib.request.urlopen(req, timeout=20) as resp:
                    ctype = resp.headers.get("Content-Type", "")
                    if resp.status != 200 or "pdf" not in ctype.lower():
                        errors.append(f"{bid}: URL returned {resp.status} {ctype!r} ({url})")
            except urllib.error.HTTPError as exc:
                errors.append(f"{bid}: URL HTTP {exc.code} ({url})")
            except Exception as exc:
                errors.append(f"{bid}: URL check error {exc} ({url})")

    for dp, _, fns in os.walk(shelf_dir):
        if "navigator" in os.path.relpath(dp, shelf_dir).split(os.sep):
            continue
        for fn in sorted(fns):
            if fn.lower().endswith(".pdf"):
                rel = os.path.relpath(os.path.join(dp, fn), shelf_dir).replace("\\", "/")
                if rel not in listed_paths:
                    errors.append(f"Untracked PDF in CCSDS shelf: {rel}")

    return errors, warnings, books


def main():
    ap = argparse.ArgumentParser(description="Verify local CCSDS PDF shelf against shelf.json.")
    ap.add_argument("--shelf-dir", default=HERE)
    ap.add_argument("--max-age-days", type=int, default=200)
    ap.add_argument("--strict-age", action="store_true")
    ap.add_argument("--check-urls", action="store_true", help="Issue HTTP HEAD requests to verify canonical_url links")
    args = ap.parse_args()

    errors, warnings, books = verify_shelf(
        shelf_dir=args.shelf_dir,
        max_age_days=args.max_age_days,
        strict_age=args.strict_age,
        check_urls=args.check_urls,
    )
    for w in warnings:
        print(f"WARN: {w}", file=sys.stderr)
    if errors:
        for e in errors:
            print(f"ERROR: {e}", file=sys.stderr)
        return 1
    print(f"OK: {len(books)}/{len(books)} CCSDS shelf PDFs verified (0 silver, 0 errors, {len(warnings)} warnings)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
