/* fault 6: includes the compiler never reads. Must NOT be flagged. */
#if 0
#include "sc_a.h"
#endif
/*
#include "sc_a.h"
*/
int f6_bad(void) { return 6; }
