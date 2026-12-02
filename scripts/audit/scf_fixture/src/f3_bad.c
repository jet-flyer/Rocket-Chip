/* fault 3 bad: reaches sc_a.h only through f3_mid_bad.h */
#include "f3_mid_bad.h"
int f3_bad(void) { return SC_A; }
