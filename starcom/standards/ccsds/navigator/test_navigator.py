#!/usr/bin/env python3
"""Unit and fidelity tests for build_navigator.py, query_ccsds.py, standard_store.py, and the CCSDS shelf."""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

try:
    import pymupdf
except ImportError:
    try:
        import fitz as pymupdf
    except ImportError:
        pymupdf = None

NAV_DIR = os.path.dirname(os.path.abspath(__file__))
CCSDS_DIR = os.path.dirname(NAV_DIR)
REPO_ROOT = os.path.abspath(os.path.join(CCSDS_DIR, "..", "..", ".."))

sys.path.insert(0, NAV_DIR)
sys.path.insert(0, CCSDS_DIR)
import build_navigator  # noqa: E402
import build_omnibus  # noqa: E402
import standard_store  # noqa: E402
import verify_shelf  # noqa: E402


def norm_ws(text):
    """Collapse PDF line-break whitespace and hyphenation for substring matching."""
    text = text.replace("\xa0", " ").replace("\u200b", "")
    text = re.sub(r"-\s+", "-", text)
    return re.sub(r"\s+", " ", text).strip()


class TestNavigator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sqlite_path = os.path.join(NAV_DIR, "data", "standard.sqlite")
        with open(os.path.join(CCSDS_DIR, "shelf.json"), "r", encoding="utf-8") as fh:
            cls.shelf = json.load(fh)
        cls.standard = standard_store.load_all_standard(cls.sqlite_path)
        with open(os.path.join(NAV_DIR, "topics.json"), "r", encoding="utf-8") as fh:
            cls.topics = json.load(fh)
        cls.books_by_id = {b["id"]: b for b in cls.standard["books"]}
        cls.shelf_by_id = {b["id"]: b for b in cls.shelf["books"]}

    def run_query(self, *args):
        cmd = [sys.executable, os.path.join(NAV_DIR, "query_ccsds.py"), *args]
        return subprocess.run(cmd, capture_output=True, text=True, check=False)

    def test_shelf_integrity_no_silver_no_tracked_pdfs_and_sana(self):
        errors, _, books = verify_shelf.verify_shelf(
            shelf_dir=CCSDS_DIR,
            check_git_clean_pdfs=True,
            check_sana=True,
        )
        self.assertEqual(errors, [])
        self.assertEqual(len(books), 23)
        self.assertEqual(len(self.standard["books"]), 23)
        # Compact SQLite FTS5 store must stay well under the old 12.62 MiB JSON+HTML footprint
        self.assertLess(os.path.getsize(self.sqlite_path), 4 * 1024 * 1024)
        for bid, bk in self.books_by_id.items():
            sb = self.shelf_by_id[bid]
            self.assertNotEqual(bk["color"], "silver")
            self.assertFalse(bk["obsolete"])
            self.assertEqual(bk["color"], sb["color"])
            self.assertEqual(bk["normative"], sb["normative"])
            self.assertEqual(bk["draft"], sb["draft"])
            self.assertEqual(bk["citation_tag"], sb["citation_tag"])
            self.assertGreater(len(bk["clauses"]), 0, f"{bid} extracted 0 clauses")

    def test_shall_word_counts_match_duke_raw(self):
        for bid, expected in build_navigator.DUKE_RAW.items():
            bk = self.books_by_id[bid]
            total = sum(s["counts"]["shall"] for s in bk["sentences"] if "shall" in s["counts"])
            self.assertEqual(total, expected, f"{bid} shall-word count {total} != {expected}")

    def test_golden_clauses_verbatim_against_raw_pymupdf(self):
        golden = [
            ("211.0-B-6", "6.2.4.8", "shall be used by the responder to acknowledge that the persistent activity has been accepted"),
            ("211.0-B-6", "4.1.3.3", "U-frame"),
            ("211.0-B-6", "6.3.1.3.2", "CARRIER_LOSS_TIMER"),
            ("133.0-B-2", "4.1.3.3.4", "Application Process Identifier"),
            ("211.1-B-4", "3.2", "Physical Layer"),
            ("211.2-B-3", "3.2.5.1", "CRC-32 shall occupy the last 32 bits of the PLTU"),
            ("210.0-G-2", "4.1.5", "change Physical Layer parameters such as data rate"),
            ("211.0-P-6.2", "3.1", "Transfer Frame protocol data units supported by CCSDS"),
            ("727.0-B-5", "4.6.4.2.1", "retransmitting the requested Metadata PDU"),
            ("727.0-B-5", "5.2.4", "ACK PDU"),
            ("727.0-B-5", "5.2.6", "NAK PDU"),
        ]
        for bid, ckey, needle in golden:
            bk = self.books_by_id[bid]
            cl = next((c for c in bk["clauses"] if c["key"] == ckey), None)
            self.assertIsNotNone(cl, f"Missing golden clause {bid} {ckey}")
            nav_blob = " ".join(
                (it.get("text") or "") for it in cl.get("content", [])
            ) + " " + (cl.get("title") or "")
            self.assertIn(needle.lower(), nav_blob.lower())

            # When local PDF cache is populated, also verify verbatim against raw PDF pages.
            pdf_path = os.path.join(CCSDS_DIR, *self.shelf_by_id[bid]["path"].split("/"))
            if pymupdf is not None and os.path.isfile(pdf_path):
                doc = pymupdf.open(pdf_path)
                p0 = cl["pdf_page"] - 1
                raw_text = " ".join(doc[p].get_text("text") for p in range(max(0, p0), min(len(doc), p0 + 3)))
                doc.close()
                self.assertIn(norm_ws(needle).lower(), norm_ws(raw_text).lower())

        # Exact modal count breakdown on 211.0-B-6 6.2.4.8
        cl = next(c for c in self.books_by_id["211.0-B-6"]["clauses"] if c["key"] == "6.2.4.8")
        sents = [s for s in self.books_by_id["211.0-B-6"]["sentences"] if s["clause"] == "6.2.4.8"]
        self.assertEqual(len(sents), 1)
        self.assertEqual(sents[0]["counts"], {"shall": 1})
        self.assertEqual(len(cl["content"]), 1)

    def test_deterministic_sqlite_generation(self):
        for bid in ("211.1-B-4", "130.0-G-4"):
            sb = self.shelf_by_id[bid]
            pdf_path = os.path.join(CCSDS_DIR, *sb["path"].split("/"))
            if pymupdf is None or not os.path.isfile(pdf_path):
                continue
            b1, _ = build_navigator.assemble_book(bid, pdf_path, sb)
            b2, _ = build_navigator.assemble_book(bid, pdf_path, sb)
            j1 = json.dumps(b1, ensure_ascii=False, separators=(",", ":"))
            j2 = json.dumps(b2, ensure_ascii=False, separators=(",", ":"))
            self.assertEqual(hashlib.sha256(j1.encode("utf-8")).hexdigest(),
                             hashlib.sha256(j2.encode("utf-8")).hexdigest())
            j_committed = json.dumps(self.books_by_id[bid], ensure_ascii=False, separators=(",", ":"))
            self.assertEqual(j1, j_committed, f"{bid} standard.sqlite entry is out of sync with build_navigator.py")

    def test_on_demand_html_and_omnibus_filter(self):
        # Verify on-demand HTML rendering from standard.sqlite into a temp dir
        tmp = tempfile.mkdtemp(prefix="rc_nav_html_")
        try:
            shutil.copytree(os.path.join(NAV_DIR, "data"), os.path.join(tmp, "data"))
            build_navigator.write_page(tmp)
            html_path = os.path.join(tmp, "index.html")
            self.assertTrue(os.path.isfile(html_path))
            self.assertGreater(os.path.getsize(html_path), 100_000)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

        # Verify Tier 2 omnibus builder excludes Silver and Yellow books
        self.assertIsNone(build_omnibus.infer_meta_from_filename("CCSDS-131.0-B-5-S.pdf"))
        self.assertIsNone(build_omnibus.infer_meta_from_filename("A02x1y4.pdf"))
        meta = build_omnibus.infer_meta_from_filename("CCSDS-727.0-B-5-EC1.pdf")
        self.assertIsNotNone(meta)
        self.assertEqual(meta["id"], "727.0-B-5")
        self.assertEqual(meta["color"], "blue")
        self.assertTrue(meta["normative"])

    def test_topics_and_shall_matrix_preservation(self):
        for topic_name, tinfo in self.topics["topics"].items():
            for ent in tinfo["entries"]:
                bid, ckey = ent["book"], ent["clause"]
                self.assertIn(bid, self.books_by_id, f"topic {topic_name} bad book {bid}")
                keys = {c["key"] for c in self.books_by_id[bid]["clauses"]}
                self.assertIn(ckey, keys, f"topic {topic_name} missing {bid} {ckey}")

        matrix_path = os.path.join(REPO_ROOT, "starcom", "docs", "SHALL_MATRIX.md")
        preserved = build_navigator.read_existing_matrix_status(matrix_path)
        for sid in ("211.0-B-6/s091", "211.0-B-6/s092", "211.0-B-6/s094",
                    "211.0-B-6/s174", "211.0-B-6/s188", "211.0-B-6/s189"):
            self.assertIn(sid, preserved, f"SHALL_MATRIX lost status for {sid}")
            self.assertIn("Supported", preserved[sid][0])

    def test_query_cli_positive_and_negative(self):
        r = self.run_query("--books", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(len(json.loads(r.stdout)["books"]), 23)

        r = self.run_query("--book", "211.0-B-6", "--clause", "6.2.4.8", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        data = json.loads(r.stdout)
        self.assertEqual(data["matches"][0]["book"]["color"], "blue")
        self.assertTrue(data["matches"][0]["book"]["normative"])

        r = self.run_query("--book", "727.0-B-5", "--clause", "4.6.4.2.1", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout)["matches"][0]["book"]["id"], "727.0-B-5")

        r = self.run_query("--pics", "DLL-89", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(any(m["pics"]["item"] == "DLL-89" for m in json.loads(r.stdout)["matches"]))

        r = self.run_query("--topic", "cfdp-file-delivery", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertGreaterEqual(len(json.loads(r.stdout)["entries"]), 7)

        r = self.run_query("--search", "CARRIER_LOSS_TIMER", "--normative-only", "--json")
        self.assertEqual(r.returncode, 0, r.stderr)
        res = json.loads(r.stdout)["results"]
        self.assertGreater(len(res), 0)
        self.assertTrue(all(it["book"]["normative"] for it in res))

        r_shall = self.run_query("--book", "727.0-B-5", "--search", "Positive Acknowledgment", "--shall-only", "--json")
        self.assertEqual(r_shall.returncode, 0, r_shall.stderr)
        self.assertGreater(len(json.loads(r_shall.stdout)["results"]), 0)

        r_green = self.run_query("--book", "210.0-G-2", "--clause", "4.1.5")
        self.assertEqual(r_green.returncode, 0, r_green.stderr)
        self.assertIn("[informative]", r_green.stdout)

        r_draft = self.run_query("--book", "211.0-P-6.2", "--clause", "3.1")
        self.assertEqual(r_draft.returncode, 0, r_draft.stderr)
        self.assertIn("[draft]", r_draft.stdout)

        # Negative lookups: must exit non-zero cleanly without Python traceback
        for args in (
            ("--book", "211.0-B-6", "--clause", "99.99.99"),
            ("--book", "999.0-B-1", "--clause", "1.1"),
            ("--topic", "no-such-topic"),
        ):
            neg = self.run_query(*args)
            self.assertNotEqual(neg.returncode, 0)
            self.assertNotIn("Traceback", neg.stderr)
            self.assertIn("ERROR:", neg.stderr)


if __name__ == "__main__":
    unittest.main()
