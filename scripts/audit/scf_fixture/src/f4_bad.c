/* fault 4 bad: include live only with DEV_MODE */
#ifdef DEV_MODE
#include "sc_a.h"
#endif
int f4_bad(void) { return 4; }
