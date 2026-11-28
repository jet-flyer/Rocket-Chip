/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by tools/stars_prox/prox_check.py from tools/stars_prox/ProxHalfDuplex.plantuml, the book tables and the project rulings
 * input chart sha256 29e0dd59ae3de00d50c211379ab5320f2b65250e18ea3e2a85c548df0eab127b
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */
#ifndef PROX_TRACE_H_
#define PROX_TRACE_H_

#ifdef __cplusplus
extern "C" {
#endif

/* One entry per S, E, PA, PC id of the chart and per ruling of project_rulings.md. what is the book's own wording of
 * the event (state name for S). book is the 211.0-B-6 table (or why there is none); page is the printed page; ref
 * is where to look (file lines of the book text, or the source of a project row or ruling). */
typedef struct ProxTrace {
    const char *id;
    const char *kind;  /* S state, E book row, PA project addition, PC project choice, R ruling */
    const char *what;
    const char *book;
    const char *page;
    const char *ref;
} ProxTrace;

extern const ProxTrace kProxTrace[];
extern const unsigned kProxTraceCount;

#ifdef __cplusplus
}
#endif

#endif /* PROX_TRACE_H_ */
