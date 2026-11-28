/* GENERATED FILE. DO NOT EDIT BY HAND.
 * Made by tools/stars_prox/convert.py from docs/plans/prox_half_duplex/ProxHalfDuplex.plantuml
 * input chart sha256 e5b60597663864075eb30c0d537e5979b4981aae70bfc4fc636394f776509793
 * Regenerate: python tools/stars_prox/regenerate.py   Check: python tools/stars_prox/regenerate.py --check
 */
#ifndef PROX_TRACE_H_
#define PROX_TRACE_H_

#ifdef __cplusplus
extern "C" {
#endif

/* One entry per S, E, PA and PC id of the chart. book is the 211.0-B-6 table (or why there is none); page is the
 * printed page. Project rows (PA, PC) are not book rows: ref names the CONFORMANCE row. */
typedef struct ProxTrace {
    const char *id;
    const char *kind;  /* S state, E book row, PA project addition, PC project choice */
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
