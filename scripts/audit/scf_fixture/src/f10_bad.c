/* fault 10 bad: include through a macro */
#define HDR "sc_a.h"
#include HDR
int f10_bad(void) { return SC_A; }
