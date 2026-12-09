#!/usr/bin/env python3
"""Query the local multi-color CCSDS navigator index from the command line."""
import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load_json(path):
    """Load UTF-8 JSON file."""
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def book_badge(book):
    """Return compact human tag like '[blue]' or '[green [informative]]'."""
    color = book.get("color", "blue")
    tag = book.get("citation_tag", "")
    return f"[{color} {tag}]" if tag else f"[{color}]"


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


def filter_books(books, book_query=None, color=None, normative_only=False):
    """Filter books by exact ID / prefix, color, and normative flag."""
    out = books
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
        pref = [b for b in out if b["id"].lower().startswith(q)]
        return pref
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


def clause_text(clause):
    """Return flattened text strings of a clause for searching/printing."""
    parts = []
    for it in clause.get("content", []):
        if it.get("t") == "table":
            parts.append(" | ".join(" ".join(row) for row in it.get("rows", [])))
        elif it.get("text"):
            parts.append(it["text"])
    return parts


def cmd_books(books, as_json):
    """List indexed books."""
    rows = []
    for b in books:
        sh = sum(1 for s in b["sentences"] if "shall" in s["counts"])
        row = book_meta_dict(b)
        row.update({"clauses": len(b["clauses"]), "shall_sentences": sh, "pics": len(b["pics"])})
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


def cmd_topic(topics_data, by_id, topic_name, as_json):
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
        bk = by_id.get(bid)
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


def cmd_clause(books, clause_raw, as_json):
    """Lookup a clause across filtered books."""
    ckey = normalize_clause_key(clause_raw)
    hits = []
    for bk in books:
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


def cmd_pics(books, query_str, as_json):
    """Lookup Annex A PICS items by item ID or substring."""
    q = query_str.strip().lower()
    hits = []
    for bk in books:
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


def cmd_search(books, query_str, shall_only, limit, as_json):
    """Token/phrase search across clauses and PICS."""
    terms = [t.lower() for t in re.findall(r'"[^"]+"|\S+', query_str)]
    if not terms:
        print("ERROR: empty search query.", file=sys.stderr)
        return 1
    results = []
    for bk in books:
        meta = book_meta_dict(bk)
        s_by_clause = {}
        for s in bk["sentences"]:
            s_by_clause.setdefault(s.get("clause") or "__front", []).append(s)
        for cl in bk["clauses"]:
            if shall_only:
                texts = [s["text"] for s in s_by_clause.get(cl["key"], []) if "shall" in s["counts"]]
            else:
                texts = ([cl.get("title") or ""] + clause_text(cl))
            blob = " ".join(texts)
            low = blob.lower()
            if not blob or not all((t.strip('"') in low) for t in terms):
                continue
            score = sum(low.count(t.strip('"')) for t in terms)
            if cl.get("title") and any(t.strip('"') in cl["title"].lower() for t in terms):
                score += 5
            if meta["normative"]:
                score += 1
            results.append({
                "score": score,
                "kind": "clause",
                "book": meta,
                "clause": cl["key"],
                "title": cl.get("title"),
                "page": cl.get("page"),
                "pdf_page": cl.get("pdf_page"),
                "snippet": blob[:220],
            })
        if not shall_only:
            for r in bk["pics"]:
                blob = f"{r['item']} {r['description']} {r['reference']} {r.get('group') or ''}"
                low = blob.lower()
                if all((t.strip('"') in low) for t in terms):
                    results.append({
                        "score": 4,
                        "kind": "pics",
                        "book": meta,
                        "item": r["item"],
                        "status": r["status"],
                        "reference": r["reference"],
                        "snippet": r["description"][:220],
                    })
    results.sort(key=lambda x: (-x["score"], x["book"]["id"]))
    results = results[:limit]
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


def cmd_citations(impl_data, books, clause_raw, as_json):
    """Lookup code citations in implementation.json for a book/clause."""
    ckey = normalize_clause_key(clause_raw)
    book_ids = {b["id"] for b in books}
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
    ap = argparse.ArgumentParser(description="Query CCSDS multi-color shelf index.")
    ap.add_argument("--data-dir", default=os.path.join(HERE, "data"))
    ap.add_argument("--topics", default=os.path.join(HERE, "topics.json"))
    ap.add_argument("--book", help="Book ID or prefix (e.g. 211.0-B-6 or 210.0)")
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
    std_path = os.path.join(args.data_dir, "standard.json")
    if not os.path.isfile(std_path):
        print(f"ERROR: missing standard index {std_path}", file=sys.stderr)
        return 1
    standard = load_json(std_path)
    all_books = standard.get("books", [])
    by_id = {b["id"]: b for b in all_books}

    if args.books:
        filtered = filter_books(all_books, args.book, args.color, args.normative_only)
        if not filtered:
            print(f"ERROR: no books matched filters (--book={args.book!r}, --color={args.color!r})", file=sys.stderr)
            return 1
        return cmd_books(filtered, args.json)

    if args.list_topics:
        return cmd_list_topics(load_json(args.topics), args.json)

    if args.topic:
        return cmd_topic(load_json(args.topics), by_id, args.topic, args.json)

    filtered = filter_books(all_books, args.book, args.color, args.normative_only)
    if not filtered:
        print(f"ERROR: no books matched filters (--book={args.book!r}, --color={args.color!r})", file=sys.stderr)
        return 1

    if args.clause:
        return cmd_clause(filtered, args.clause, args.json)
    if args.pics:
        return cmd_pics(filtered, args.pics, args.json)
    if args.search:
        return cmd_search(filtered, args.search, args.shall_only, args.limit, args.json)
    if args.citations:
        impl = load_json(os.path.join(args.data_dir, "implementation.json"))
        return cmd_citations(impl, filtered, args.citations, args.json)
    return 1


if __name__ == "__main__":
    sys.exit(main())
