# Deprecated document snapshots

Frozen copies of guidance that was rewritten in place. **Not current
procedure.** If a rewrite dropped a caveat, look here, then put the
caveat into the live doc — do not start following these recipes again.

| Snapshot | Taken from | Live replacement |
|---|---|---|
| `FLASHING.md` | `origin/main` `9f8aef4` | `docs/FLASHING.md` |
| `DEBUG_PROBE_NOTES.md` | `origin/main` `9f8aef4` | `docs/agents/DEBUG_PROBE_NOTES.md` |
| `MULTICORE_RULES.md` | `origin/main` `7aa43ed6` (superseded by Stage 2B Core 1 SRAM + `ACCESSCTRL`) | `docs/AO_ARCHITECTURE.md`, `docs/hardware/PIO_BUDGET.md`, OEM `docs/hardware/datasheets/rp2350-datasheet.pdf` |

STEMMA note that caused the rewrite: OpenOCD `program` / `reset halt`
is MCU-only SYSRESETREQ while QT 3V3 stays up (Analog AN-686). USB
unplug is recovery, not a step.
