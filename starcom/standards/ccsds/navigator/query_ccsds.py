#!/usr/bin/env python3
"""Query the local multi-color CCSDS navigator SQLite FTS5 index from the command line."""
import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import standard_store  # noqa: E402


def load_json(path):
    """Load UTF-8 JSON file."""
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def book_meta_dict(book):
    """Return standard metadata summary for JSON output."""
    return {
        "id": book["id"],
        "title": book.get("title"),
        "color": book.get("color"),
        "category": book.get("category"),
        "normative": bool(book.get("normative", True)),
        "draft": bool(book.get("draft", False)),
        "obsolete": bool(book.get("obsolete", False)),
        "citation_tag": book.get("citation_tag", ""),
        "pdf": book.get("pdf"),
    }


def filter_summaries(summaries, book_query=None, color=None, normative_only=False):
    """Filter book summaries by exact ID / prefix, color, and normative flag."""
    out = summaries
    if color:
        cl = color.lower()
        out = [b for b in out if (b.get("color") or "").lower() == cl]
    if normative_only:
        out = [b for b in out if b.get("normative")]
    if book_query:
        q = book_query.strip().lower()
        exact = [b for b in out if b["id"].lower() == q]
        if exact:
            return exact
        return [b for b in out if b["id"].lower().startswith(q)]
    return out


def normalize_clause_key(raw):
    """Normalize user clause input ('annex d' -> 'ANNEX D', '6.2.4.8' -> '6.2.4.8')."""
    k = raw.strip()
    m = re.match(r"^annex\s+([a-z])$", k, re.I)
    if m:
        return "ANNEX " + m.group(1).upper()
    if re.match(r"^[a-z]\d+(?:\.\d+)*$", k):
        return k[0].upper() + k[1:]
    return k


class StoreBundle:
    """Unified read-only view across Tier 1 standard.sqlite and optional Tier 2 omnibus.sqlite."""

    def __init__(self, db_paths, legacy_json_path=None):
        self.db_paths = [p for p in db_paths if p and os.path.isfile(p)]
        self.legacy_json = load_json(legacy_json_path) if (not self.db_paths and legacy_json_path and os.path.isfile(legacy_json_path)) else None
        self._book_cache = {}
        self._summaries = []
        self._owner_db = {}

        if self.db_paths:
            seen = set()
            for p in self.db_paths:
                for row in standard_store.list_book_summaries(p):
                    if row["id"] in seen:
                        continue
                    seen.add(row["id"])
                    self._summaries.append(row)
                    self._owner_db[row["id"]] = p
        elif self.legacy_json:
            for b in self.legacy_json.get("books", []):
                sh = sum(1 for s in b["sentences"] if "shall" in s["counts"])
                row = book_meta_dict(b)
                row.update({"clauses": len(b["clauses"]), "shall_sentences": sh, "pics": len(b["pics"])})
                self._summaries.append(row)
                self._book_cache[b["id"]] = b

    @property
    def summaries(self):
        return self._summaries

    def get_book(self, bid):
        if bid in self._book_cache:
            return self._book_cache[bid]
        db = self._owner_db.get(bid)
        if not db:
            return None
        bk = standard_store.load_book(db, bid)
        if bk is not None:
            self._book_cache[bid] = bk
        return bk

    def search(self, query_str, book_ids, shall_only, limit):
        if self.db_paths:
            combined = []
            for p in self.db_paths:
                owned = [bid for bid in book_ids if self._owner_db.get(bid) == p]
                if not owned:
                    continue
                combined.extend(standard_store.fts_search(p, query_str, owned, shall_only, limit))
            combined.sort(key=lambda x: (-x["score"], x["book"]["id"]))
            return combined[:limit]
        # Legacy JSON fallback
        terms = [t.lower().strip('"') for t in re.findall(r'"[^"]+"|\S+', query_str)]
        results = []
        for bid in book_ids:
            bk = self.get_book(bid)
            if not bk:
                continue
            meta = book_meta_dict(bk)
            for cl in bk["clauses"]:
                blob = (cl.get("title") or "") + " " + " ".join(it.get("text", "") for it in cl.get("content", []))
                low = blob.lower()
                if all(t in low for t in terms):
                    results.append({
                        "score": sum(low.count(t) for t in terms) + (1 if meta["normative"] else 0),
                        "kind": "clause",
                        "book": meta,
                        "clause": cl["key"],
                        "title": cl.get("title"),
                        "page": cl.get("page"),
                        "pdf_page": cl.get("pdf_page"),
                        "snippet": blob[:220],
                    })
        results.sort(key=lambda x: (-x["score"], x["book"]["id"]))
        return results[:limit]


def cmd_books(summaries, as_json):
    """List indexed books."""
    rows = []
    for r in summaries:
        row = book_meta_dict(r)
        row.update({"clauses": r["clauses"], "shall_sentences": r["shall_sentences"], "pics": r["pics"]})
        rows.append(row)
    if as_json:
        print(json.dumps({"books": rows}, indent=2, ensure_ascii=False))
        return 0
    for r in rows:
        tag = f" {r['citation_tag']}" if r["citation_tag"] else ""
        print(f"{r['id']:12s} [{r['color']:5s}]{tag:14s} clauses={r['clauses']:3d} shall={r['shall_sentences']:3d} pics={r['pics']:3d}  {r['title']}")
    return 0


def cmd_list_topics(topics_data, as_json):
    """List topic keys and summaries."""
    topics = topics_data.get("topics", {})
    if as_json:
        print(json.dumps({"topics": topics}, indent=2, ensure_ascii=False))
        return 0
    for name, info in topics.items():
        print(f"{name:26s} ({len(info.get('entries', []))} refs) - {info.get('summary', '')}")
    return 0


def cmd_topic(topics_data, store, topic_name, as_json):
    """Display one curated cross-book topic."""
    topics = topics_data.get("topics", {})
    if topic_name not in topics:
        print(f"ERROR: unknown topic {topic_name!r}. Use --list-topics to inspect valid keys.", file=sys.stderr)
        return 1
    tinfo = topics[topic_name]
    resolved = []
    for ent in tinfo.get("entries", []):
        bid = ent["book"]
        ckey = normalize_clause_key(ent["clause"])
        bk = store.get_book(bid)
        if not bk:
            print(f"ERROR: topic {topic_name!r} references missing book {bid!r}", file=sys.stderr)
            return 1
        cl = next((c for c in bk["clauses"] if c["key"] == ckey), None)
        if not cl:
            print(f"ERROR: topic {topic_name!r} references missing clause {bid} {ckey}", file=sys.stderr)
            return 1
        resolved.append({
            "book": bid,
            "color": bk.get("color"),
            "normative": bool(bk.get("normative")),
            "draft": bool(bk.get("draft")),
            "citation_tag": bk.get("citation_tag", ""),
            "clause": ckey,
            "clause_title": cl.get("title"),
            "page": cl.get("page"),
            "pdf_page": cl.get("pdf_page"),
            "note": ent.get("note", ""),
        })
    if as_json:
        print(json.dumps({"topic": topic_name, "summary": tinfo.get("summary"), "entries": resolved}, indent=2, ensure_ascii=False))
        return 0
    print(f"Topic: {topic_name}")
    print(f"Summary: {tinfo.get('summary')}")
    for r in resolved:
        tag = f" {r['citation_tag']}" if r["citation_tag"] else ""
        ttl = r["clause_title"] or "(paragraph)"
        print(f"  - CCSDS {r['book']} [{r['color']}]{tag} §{r['clause']} ({ttl}) p.{r['page']} -> {r['note']}")
    return 0


def cmd_clause(store, summaries, clause_raw, as_json):
    """Lookup a clause across filtered books."""
    ckey = normalize_clause_key(clause_raw)
    hits = []
    for sm in summaries:
        bk = store.get_book(sm["id"])
        if not bk:
            continue
        cl = next((c for c in bk["clauses"] if c["key"] == ckey), None)
        if not cl:
            continue
        sents = [s for s in bk["sentences"] if s.get("clause") == ckey]
        pics = [r for r in bk["pics"] if ckey in (r.get("ref_clauses") or [])]
        xrefs = [x for x in bk["crossrefs"] if x.get("source_clause") == ckey]
        hits.append({
            "book": book_meta_dict(bk),
            "clause": cl,
            "sentences": sents,
            "pics": pics,
            "crossrefs": xrefs,
        })
    if not hits:
        print(f"ERROR: clause {ckey!r} not found in matched books.", file=sys.stderr)
        return 1
    if as_json:
        print(json.dumps({"clause": ckey, "matches": hits}, indent=2, ensure_ascii=False))
        return 0
    for h in hits:
        bk = h["book"]
        cl = h["clause"]
        tag = f" {bk['citation_tag']}" if bk["citation_tag"] else ""
        print(f"=== CCSDS {bk['id']} [{bk['color']}]{tag} §{cl['key']} : {cl.get('title') or ''} (p.{cl.get('page')}, PDF p.{cl.get('pdf_page')}) ===")
        for it in cl.get("content", []):
            if it.get("t") == "table":
                for row in it.get("rows", []):
                    print("  | " + " | ".join(row) + " |")
            else:
                prefix = f"[{it['label']}] " if it.get("label") else ""
                print(f"  {prefix}{it.get('text', '')} (p.{it.get('page')})")
        if h["sentences"]:
            print("  -- Modal sentences --")
            for s in h["sentences"]:
                print(f"  [{s['kind']}] {s['text']}")
        if h["pics"]:
            print("  -- Related Annex A PICS --")
            for r in h["pics"]:
                print(f"  {r['item']} ({r['status']}): {r['description']}")
    return 0


def cmd_pics(store, summaries, query_str, as_json):
    """Lookup Annex A PICS items by item ID or substring."""
    q = query_str.strip().lower()
    hits = []
    for sm in summaries:
        if sm["pics"] == 0:
            continue
        bk = store.get_book(sm["id"])
        if not bk:
            continue
        for row in bk["pics"]:
            hay = " ".join([
                row.get("item", ""),
                row.get("description", ""),
                row.get("reference", ""),
                row.get("group") or "",
            ]).lower()
            if q == row.get("item", "").lower() or q in hay:
                hits.append({"book": book_meta_dict(bk), "pics": row})
    if not hits:
        print(f"ERROR: no PICS entries matched {query_str!r}.", file=sys.stderr)
        return 1
    if as_json:
        print(json.dumps({"query": query_str, "matches": hits}, indent=2, ensure_ascii=False))
        return 0
    for h in hits:
        bk = h["book"]
        r = h["pics"]
        tag = f" {bk['citation_tag']}" if bk["citation_tag"] else ""
        print(f"CCSDS {bk['id']} [{bk['color']}]{tag} PICS {r['item']} ({r['status']}) Ref={r['reference']} -> {r['description']}")
    return 0


def cmd_search(store, summaries, query_str, shall_only, limit, as_json):
    """FTS5 BM25 search across clauses and PICS."""
    book_ids = [s["id"] for s in summaries]
    results = store.search(query_str, book_ids, shall_only, limit)
    if not results:
        print(f"ERROR: no matches for {query_str!r}.", file=sys.stderr)
        return 1
    if as_json:
        print(json.dumps({"query": query_str, "count": len(results), "results": results}, indent=2, ensure_ascii=False))
        return 0
    for r in results:
        bk = r["book"]
        tag = f" {bk['citation_tag']}" if bk["citation_tag"] else ""
        if r["kind"] == "clause":
            print(f"CCSDS {bk['id']} [{bk['color']}]{tag} §{r['clause']} ({r['title'] or ''}) p.{r['page']}: {r['snippet']}")
        else:
            print(f"CCSDS {bk['id']} [{bk['color']}]{tag} PICS {r['item']} ({r['status']}) Ref={r['reference']}: {r['snippet']}")
    return 0


def cmd_citations(impl_data, summaries, clause_raw, as_json):
    """Lookup code citations in implementation.json for a book/clause."""
    ckey = normalize_clause_key(clause_raw)
    book_ids = {b["id"] for b in summaries}
    hits = [c for c in impl_data.get("citations", []) if c.get("book") in book_ids and c.get("target") == ckey]
    if not hits:
        print(f"ERROR: no code citations for {ckey!r} in matched books.", file=sys.stderr)
        return 1
    if as_json:
        print(json.dumps({"clause": ckey, "citations": hits}, indent=2, ensure_ascii=False))
        return 0
    for c in hits:
        print(f"{c['book']} §{c['target']} -> {c['file']}:{c['line']}  {c['text']}")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Query CCSDS multi-color shelf SQLite FTS5 index.")
    ap.add_argument("--data-dir", default=os.path.join(HERE, "data"))
    ap.add_argument("--topics", default=os.path.join(HERE, "topics.json"))
    ap.add_argument("--omnibus", nargs="?", const=os.path.join(REPO_ROOT, "tools_external", "ccsds_omnibus", "omnibus.sqlite"),
                    default=None, help="Also query Tier 2 local omnibus.sqlite if present")
    ap.add_argument("--book", help="Book ID or prefix (e.g. 211.0-B-6 or 727.0)")
    ap.add_argument("--color", help="Filter by CCSDS book color (blue, green, pink, red, ...)")
    ap.add_argument("--normative-only", action="store_true", help="Restrict to normative books only")
    ap.add_argument("--shall-only", action="store_true", help="Restrict --search to sentences containing shall")
    ap.add_argument("--limit", type=int, default=20)
    ap.add_argument("--json", action="store_true", help="Emit structured JSON output")

    grp = ap.add_mutually_exclusive_group(required=True)
    grp.add_argument("--books", action="store_true", help="List indexed books")
    grp.add_argument("--list-topics", action="store_true", help="List cross-book engineering topics")
    grp.add_argument("--topic", help="Lookup curated topic across all colors")
    grp.add_argument("--clause", help="Lookup verbatim clause text and modal sentences")
    grp.add_argument("--pics", help="Search Annex A PICS items")
    grp.add_argument("--search", help="Search clause text and PICS")
    grp.add_argument("--citations", help="Lookup repository code citations for a clause")

    args = ap.parse_args()
    sqlite_path = os.path.join(args.data_dir, "standard.sqlite")
    legacy_json_path = os.path.join(args.data_dir, "standard.json")
    db_paths = [sqlite_path]
    if args.omnibus:
        db_paths.append(args.omnibus)

    store = StoreBundle(db_paths, legacy_json_path=legacy_json_path)
    if not store.summaries:
        print(f"ERROR: missing standard index in {args.data_dir} (expected standard.sqlite)", file=sys.stderr)
        return 1

    if args.books:
        filtered = filter_summaries(store.summaries, args.book, args.color, args.normative_only)
        if not filtered:
            print(f"ERROR: no books matched filters (--book={args.book!r}, --color={args.color!r})", file=sys.stderr)
            return 1
        return cmd_books(filtered, args.json)

    if args.list_topics:
        return cmd_list_topics(load_json(args.topics), args.json)

    if args.topic:
        return cmd_topic(load_json(args.topics), store, args.topic, args.json)

    filtered = filter_summaries(store.summaries, args.book, args.color, args.normative_only)
    if not filtered:
        print(f"ERROR: no books matched filters (--book={args.book!r}, --color={args.color!r})", file=sys.stderr)
        return 1

    if args.clause:
        return cmd_clause(store, filtered, args.clause, args.json)
    if args.pics:
        return cmd_pics(store, filtered, args.pics, args.json)
    if args.search:
        return cmd_search(store, filtered, args.search, args.shall_only, args.limit, args.json)
    if args.citations:
        impl = load_json(os.path.join(args.data_dir, "implementation.json"))
        return cmd_citations(impl, filtered, args.citations, args.json)
    return 1


if __name__ == "__main__":
    sys.exit(main())
