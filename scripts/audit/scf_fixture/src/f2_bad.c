/* fault 2 bad: safety-critical TU includes a not-safety-critical header */
#include "nsc_b.h"
int f2_bad(void) { return NSC_B; }
