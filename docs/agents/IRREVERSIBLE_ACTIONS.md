# Irreversible and Destructive Actions Policy

**Purpose:** Prevent AI agents from triggering permanent physical, hardware, non-volatile, or repository state changes without human control.

**Classification basis:** Ties directly to the project safety and assurance model in [`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md) — **NASA-STD-8739.8B** (§4.2 Safety-Critical, §3.2 Mission-Critical) and **MIL-STD-882E** (Table I Severity, Table IV Software Control Categories, Preliminary Hazards `H1`–`H7`).

---

## Core Rule

Never activate an irreversible or destructive action automatically. This rule applies even when a bench gate is blocked, a script fails, or existing onboard data looks stale or unimportant.

All examples below are **illustrative, not exhaustive**.

> **Rule of thumb:** If an action changes physical safety state, destroys non-volatile or mission data, or cannot be cleanly undone in one safe command, do not execute it automatically.

---

## Action Classes

### Class A — Physical and Safety-Critical IRL Actions

- **Tie-in:** NASA-STD-8739.8B §4.2 Safety-Critical; MIL-STD-882E Severity Catastrophic–Critical; Control Categories 1–2 (Autonomous / Semi-Autonomous); Hazards `H1`, `H2`, `H3`, `H6`.
- **Rule:** **Agents must never trigger or execute Class A actions.** An agent may only state that a Class A action is needed and provide the human operator with the exact manual procedure. The human operator performs the action directly.
- **Non-exhaustive examples:**
  - Arming or firing live pyrotechnic channels or actuators.
  - Disabling hardware interlocks, physical safeties, or arm-inhibits.
  - Programming RP2350 OTP / eFuse memory (`picotool otp set`, `picotool otp load`, or firmware OTP writes — physical antifuses are permanently blown `0` → `1` once).
  - Changing live power rails or RF PA output above approved bench limits.

### Class B — Permanent Non-Volatile and Mission-Critical Data Loss

- **Tie-in:** NASA-STD-8739.8B §3.2 Mission-Critical; MIL-STD-882E Severity Critical–Marginal.
- **Rule:** **Never activate automatically.** Propose the action, name the exact target (board USB serial / COM port, flash region, or storage device) and the data that will be destroyed, and wait for explicit user confirmation before executing.
- **Non-exhaustive examples:**
  - Erasing onboard flash flight logs (`x` → `YES`, `picotool erase`, SWD mass-erase).
  - Running automated post-offload erase (`--auto-erase` or CFDP Filestore Delete).
  - Clearing, resetting, or overwriting stored sensor calibration or board configuration in non-volatile memory.
  - Formatting or wiping SD cards or external storage media.

### Class C — Irreversible Repository, Local, or External State

- **Tie-in:** Engineering assurance and data-preservation gate.
- **Rule:** **Never activate automatically.** Propose the action, name the exact target path, branch, or remote, and wait for explicit user confirmation before executing.
- **Non-exhaustive examples:**
  - `git reset --hard`, `git clean -fd`, force-pushing, rewriting pushed history, or dropping stashes/branches.
  - Deleting untracked user files, bench captures, or logs outside agent-owned scratch directories.
  - Deleting remote artifacts or modifying external services/branches outside the current task scope.

---

## Reporting Format (Before Any Class B/C Execution, or When Proposing Class A)

State four items clearly:

1. **Class:** `Class A` (operator-only), `Class B` (NVM/data loss), or `Class C` (repo/local/external).
2. **Target:** Exact board serial/COM port, flash region, file path, or git ref.
3. **Permanent effect:** Exactly what state or data will be changed or lost.
4. **Action:** For Class A, provide the manual operator steps only. For Class B/C, wait for explicit user approval before running.
