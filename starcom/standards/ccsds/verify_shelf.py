#!/usr/bin/env python3
"""Verify and optionally fetch the local CCSDS multi-color PDF shelf and SANA cache."""
import argparse
import datetime
import hashlib
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request

try:
    import pymupdf
except ImportError:
    try:
        import fitz as pymupdf
    except ImportError:
        pymupdf = None

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
UA = {"User-Agent": "Mozilla/5.0 RocketChip-CCSDS-Shelf/2.0"}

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


def _fetch_verified(url, dest, expected_sha256, expect_pdf=True, expected_pages=None):
    """Download url to dest via temp file, verifying sha256 (and PDF header/pages)."""
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    tmp = dest + ".part"
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=45) as resp:
        data = resp.read()
    with open(tmp, "wb") as fh:
        fh.write(data)
    try:
        if expect_pdf and data[:4] != b"%PDF":
            raise ValueError(f"bad PDF header {data[:4]!r}")
        digest = hashlib.sha256(data).hexdigest()
        if expected_sha256 and digest != expected_sha256:
            raise ValueError(f"sha256 mismatch (got {digest}, expected {expected_sha256})")
        if expect_pdf and expected_pages is not None and pymupdf is not None:
            doc = pymupdf.open(tmp)
            npages = len(doc)
            doc.close()
            if npages != expected_pages:
                raise ValueError(f"page count {npages} != expected {expected_pages}")
        os.replace(tmp, dest)
    except Exception:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise


def fetch_shelf(shelf_dir=HERE, include_sana=True):
    """Download any missing Tier 1 PDFs (and SANA XSDs) into gitignored local paths."""
    shelf_path = os.path.join(shelf_dir, "shelf.json")
    with open(shelf_path, "r", encoding="utf-8") as fh:
        manifest = json.load(fh)

    fetched = []
    skipped = []
    errors = []

    for b in manifest.get("books", []):
        bid = b.get("id", "<missing>")
        rel = b.get("path", "").replace("\\", "/")
        dest = os.path.join(shelf_dir, *rel.split("/"))
        if os.path.isfile(dest) and sha256_file(dest) == b.get("sha256"):
            skipped.append(bid)
            continue
        url = b.get("canonical_url", "")
        if not url:
            errors.append(f"{bid}: missing canonical_url")
            continue
        try:
            _fetch_verified(url, dest, b.get("sha256"), expect_pdf=True, expected_pages=b.get("pages"))
            fetched.append(bid)
        except Exception as exc:
            errors.append(f"{bid}: fetch failed from {url}: {exc}")

    if include_sana:
        for art in manifest.get("sana_artifacts", []):
            aid = art.get("id", "<missing>")
            rel = art.get("path", "").replace("\\", "/")
            dest = os.path.join(shelf_dir, *rel.split("/"))
            if os.path.isfile(dest) and sha256_file(dest) == art.get("sha256"):
                skipped.append(aid)
                continue
            url = art.get("canonical_url", "")
            try:
                _fetch_verified(url, dest, art.get("sha256"), expect_pdf=False)
                fetched.append(aid)
            except Exception as exc:
                errors.append(f"{aid}: fetch failed from {url}: {exc}")

    return fetched, skipped, errors


def check_no_tracked_pdfs(shelf_dir=HERE):
    """Return errors if any .pdf files under shelf_dir are tracked by Git."""
    errors = []
    try:
        rel_dir = os.path.relpath(shelf_dir, REPO_ROOT).replace("\\", "/")
        r = subprocess.run(
            ["git", "-C", REPO_ROOT, "ls-files", "--", f"{rel_dir}/*.pdf", f"{rel_dir}/**/*.pdf"],
            capture_output=True, text=True, check=False,
        )
        if r.returncode == 0:
            tracked = [ln.strip() for ln in r.stdout.splitlines() if ln.strip().lower().endswith(".pdf")]
            for p in tracked:
                errors.append(f"PDF must not be tracked in Git (keep in local cache via --fetch): {p}")
    except OSError:
        pass
    return errors


def check_sana_collisions(shelf_dir=HERE, repo_root=REPO_ROOT):
    """Verify RocketChip/Starcom CFDP checksum types and entity IDs against sana_snapshot.json."""
    errors = []
    snap_path = os.path.join(shelf_dir, "sana_snapshot.json")
    if not os.path.isfile(snap_path):
        return [f"Missing SANA snapshot: {snap_path}"]
    with open(snap_path, "r", encoding="utf-8") as fh:
        snap = json.load(fh)

    ck_entries = snap.get("cfdp_checksum_identifiers", {}).get("entries", {})
    pdu_h = os.path.join(repo_root, "starcom", "include", "starcom", "cfdp", "pdu.h")
    if os.path.isfile(pdu_h):
        with open(pdu_h, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        for m in re.finditer(r"\bk(Modular|Proximity1|Crc32c|Crc32|Null)\s*=\s*(\d+)[uU]?", text):
            name, val = m.group(1), m.group(2)
            ent = ck_entries.get(val)
            if not ent or ent.get("reserved"):
                errors.append(f"CFDP ChecksumType::{name}={val} collides with reserved/unknown SANA ID")

    ent_info = snap.get("cfdp_entity_id", {})
    emin = int(ent_info.get("range_min", 0))
    emax = int(ent_info.get("range_max", 0))
    usb_h = os.path.join(repo_root, "src", "logging", "cfdp_usb_offload.h")
    if os.path.isfile(usb_h):
        with open(usb_h, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        for m in re.finditer(r"kCfdp\w*EntityId\s*=\s*(0x[0-9A-Fa-f]+|\d+)[uU]?", text):
            val = int(m.group(1), 0)
            if not (emin <= val <= emax):
                errors.append(f"CFDP entity ID {val} outside SANA unmanaged range [{emin}, {emax}]")

    return errors


def verify_shelf(
    shelf_dir=HERE,
    max_age_days=200,
    strict_age=False,
    check_urls=False,
    manifest_only=False,
    require_pdfs=False,
    check_git_clean_pdfs=True,
    check_sana=False,
):
    """Run manifest + local PDF cache (and optional URL/SANA) checks over shelf.json."""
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

    if check_git_clean_pdfs:
        errors.extend(check_no_tracked_pdfs(shelf_dir))

    seen_ids = set()
    listed_paths = set()
    missing_local = 0
    today = datetime.date.today()

    for b in books:
        bid = b.get("id", "<missing>")
        rel = b.get("path", "")
        if bid in seen_ids:
            errors.append(f"{bid}: duplicate book id in shelf.json")
        seen_ids.add(bid)

        norm_rel = rel.replace("\\", "/")
        listed_paths.add(norm_rel)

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

        if not b.get("sha256") or len(b.get("sha256", "")) != 64:
            errors.append(f"{bid}: missing or invalid 64-hex sha256 in shelf.json")
        if not b.get("canonical_url"):
            errors.append(f"{bid}: missing canonical_url in shelf.json")

        lv = b.get("last_verified")
        try:
            lv_date = datetime.date.fromisoformat(lv)
            age = (today - lv_date).days
            if age > max_age_days:
                msg = f"{bid}: last_verified {lv} is {age} days old (> {max_age_days})"
                (errors if strict_age else warnings).append(msg)
        except Exception:
            errors.append(f"{bid}: invalid last_verified date {lv!r}")

        if not manifest_only:
            full = os.path.join(shelf_dir, *norm_rel.split("/"))
            if not os.path.isfile(full):
                missing_local += 1
                msg = f"{bid}: local PDF not cached ({norm_rel}); run `verify_shelf.py --fetch`"
                (errors if require_pdfs else warnings).append(msg)
            else:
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
                if pymupdf is not None:
                    try:
                        doc = pymupdf.open(full)
                        npages = len(doc)
                        doc.close()
                        if npages != b.get("pages"):
                            errors.append(f"{bid}: page count {npages} != expected {b.get('pages')}")
                    except Exception as exc:
                        errors.append(f"{bid}: PyMuPDF failed to open {norm_rel}: {exc}")

        if check_urls:
            url = b.get("canonical_url", "")
            if url:
                req = urllib.request.Request(url, method="HEAD", headers=UA)
                try:
                    with urllib.request.urlopen(req, timeout=20) as resp:
                        ctype = resp.headers.get("Content-Type", "")
                        if resp.status != 200 or "pdf" not in ctype.lower():
                            errors.append(f"{bid}: URL returned {resp.status} {ctype!r} ({url})")
                except urllib.error.HTTPError as exc:
                    errors.append(f"{bid}: URL HTTP {exc.code} ({url})")
                except Exception as exc:
                    errors.append(f"{bid}: URL check error {exc} ({url})")

    # Verify cached SANA artifacts if present locally
    if not manifest_only:
        for art in manifest.get("sana_artifacts", []):
            aid = art.get("id", "<missing>")
            rel = art.get("path", "").replace("\\", "/")
            full = os.path.join(shelf_dir, *rel.split("/"))
            if os.path.isfile(full):
                digest = sha256_file(full)
                if digest != art.get("sha256"):
                    errors.append(f"sana:{aid}: sha256 mismatch (got {digest}, expected {art.get('sha256')})")

        for dp, _, fns in os.walk(shelf_dir):
            rel_dp = os.path.relpath(dp, shelf_dir).split(os.sep)
            if "navigator" in rel_dp or "cache" in rel_dp:
                continue
            for fn in sorted(fns):
                if fn.lower().endswith(".pdf"):
                    rel = os.path.relpath(os.path.join(dp, fn), shelf_dir).replace("\\", "/")
                    if rel not in listed_paths:
                        errors.append(f"Untracked PDF in CCSDS shelf: {rel}")

    if check_sana:
        errors.extend(check_sana_collisions(shelf_dir))

    return errors, warnings, books


def main():
    ap = argparse.ArgumentParser(description="Verify/fetch local CCSDS PDF shelf against shelf.json.")
    ap.add_argument("--shelf-dir", default=HERE)
    ap.add_argument("--max-age-days", type=int, default=200)
    ap.add_argument("--strict-age", action="store_true")
    ap.add_argument("--fetch", action="store_true", help="Download missing PDFs and SANA XSDs into gitignored local cache")
    ap.add_argument("--manifest-only", action="store_true", help="Validate shelf.json manifest without requiring local PDFs")
    ap.add_argument("--require-pdfs", action="store_true", help="Fail if any local PDF is missing")
    ap.add_argument("--check-urls", action="store_true", help="Issue HTTP HEAD requests to verify canonical_url links")
    ap.add_argument("--check-sana", action="store_true", help="Check local CFDP/APID constants against sana_snapshot.json")
    args = ap.parse_args()

    if args.fetch:
        fetched, skipped, fetch_errs = fetch_shelf(shelf_dir=args.shelf_dir)
        print(f"FETCH: downloaded={len(fetched)} cached={len(skipped)} errors={len(fetch_errs)}")
        if fetched:
            print("  downloaded:", ", ".join(fetched))
        if fetch_errs:
            for e in fetch_errs:
                print(f"ERROR: {e}", file=sys.stderr)
            return 1

    errors, warnings, books = verify_shelf(
        shelf_dir=args.shelf_dir,
        max_age_days=args.max_age_days,
        strict_age=args.strict_age,
        check_urls=args.check_urls,
        manifest_only=args.manifest_only,
        require_pdfs=args.require_pdfs,
        check_sana=args.check_sana,
    )
    for w in warnings:
        print(f"WARN: {w}", file=sys.stderr)
    if errors:
        for e in errors:
            print(f"ERROR: {e}", file=sys.stderr)
        return 1
    print(f"OK: {len(books)}/{len(books)} CCSDS shelf manifest entries verified (0 silver, 0 tracked PDFs, 0 errors, {len(warnings)} warnings)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
