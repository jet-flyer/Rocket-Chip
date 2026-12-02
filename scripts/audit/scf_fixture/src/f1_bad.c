/* fault 1 bad: not-safety-critical TU includes a safety-critical header */
#include "sc_a.h"
int f1_bad(void) { return SC_A; }
