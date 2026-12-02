# scf_graph twin fixture

Bad and good twins for scripts/test_scf_graph.py (part_twins). Each
fault file `fN_bad` has a near-identical clean twin `fN_good`. The test
copies this tree to a temp dir, builds it twice (DEV_MODE ON and OFF) with
the host C compiler, and runs scf_graph on it. Requirement numbers (R1-R14)
are in the module docstring of scripts/audit/scf_graph.py. Not firmware:
no build of the flight images reads this tree.
