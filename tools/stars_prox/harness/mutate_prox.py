#!/usr/bin/env python3
"""Mutation check input: copy the generated Prox.c with ONE transition target changed (S50 --E39--> S56 now goes to
S54). The table test built from the mutant must FAIL (ctest runs it with WILL_FAIL). If the table test still passes,
it cannot see a wrong transition and is worthless. Usage: mutate_prox.py <Prox.c> <out.c>"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
old = "return Q_TRAN(&Prox_HalfDuplex_S56_TokenPassOrCOMMCHANGE);"
new = "return Q_TRAN(&Prox_HalfDuplex_S54_TerminateReply);"
if src.count(old) < 1:
    raise SystemExit("mutation site not found: the generated code changed shape")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src.replace(old, new, 1))
