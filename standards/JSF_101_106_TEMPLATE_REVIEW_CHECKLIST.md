# JSF AV Rules 101–106 Template Review Checklist

**Purpose:** Reusable inspection checklist for every C++ template introduced or audited in RocketChip.

**External Basis (non-circular authority):**
- **JSF AV C++ Coding Standards** (Lockheed Martin 2RDU00001 Rev C, December 2005), **AV Rules 101–106 (Templates)**
- **IEEE Std 1028-2008**, Section 6 (*Software Inspection*)
- **RTCA DO-178C**, Section 6.3.4 (*Source Code Reviews and Analyses*)

**Inspection Order:** Run and record this review **after** building and testing the code, walking **exact JSF AV book rule order (`101 -> 102 -> 103 -> 104 -> 105 -> 106`)**.

---

## 1. Artifact Metadata

- **Template under review:** `<namespace::TemplateName<...>>`
- **Source location:** `<path/to/header.h#Lxx-Lyy>`
- **Review date / author / reviewer:** `<YYYY-MM-DD>` / `<author>` / `<reviewer / Nathan sign-off>`
- **Commit / branch:** `<branch @ sha>`

---

## 2. Concrete Instantiation Manifest

Enumerate every concrete instantiation built across host tests and flight images (vehicle + station, desk + field, and opt-in build flags if any):

| Instantiation | Build Targets | Purpose / Call Sites | Static & ABI Properties Checked |
|---|---|---|---|
| `<TemplateName<Type1>>` | `<targets>` | `<call sites>` | `<sizeof, trivial copy, standard layout>` |

---

## 3. Book-Order Rule Walkthrough (`JSF AV 101–106`)

### AV Rule 101 (*Shall*) — Template Definition and Instantiation Review

- **Verbatim rule intent (2RDU00001):** Templates shall be reviewed (1) in isolation considering assumptions/requirements placed on their arguments, and (2) with respect to all functions instantiated by actual arguments.
- **Part 1 — Isolated definition check:**
  - [ ] Type assumptions on each template parameter are explicitly documented and minimal.
  - [ ] No undefined behavior, implicit narrowing, heap use, exceptions, or hidden control flow exists inside the template.
  - [ ] Struct/member types satisfy RocketChip safety constraints (`constexpr`-safe, no uninitialized members when aggregate-initialized, fixed-width arithmetic types where applicable).
- **Part 2 — Per-instantiation check:**
  - [ ] Every concrete instantiation in Section 2 is inspected for size, alignment, signed/unsigned bounds, `NaN`/`Inf` behavior (for floats), and misuse at every call site.
- **Evidence / notes:** `<record findings>`

### AV Rule 102 (*Shall*) — Test Coverage of All Instantiations

- **Verbatim rule intent (2RDU00001):** Template tests shall be created to cover all actual template instantiations.
- **Checks:**
  - [ ] Every concrete instantiation in Section 2 has dedicated unit tests in `test/`.
  - [ ] Boundary cases (disabled state, zero value when valid, out-of-range/cross-field rejection in generator or validation tests, layout `static_assert`s) are exercised for each instantiation.
  - [ ] All tests executed and passing after the final edit (`ctest` result cited).
- **Evidence / test names:** `<test suite and test names>`

### AV Rule 103 (*Should*) — Template Argument Constraints

- **Verbatim rule intent (2RDU00001):** Constraint checks should be applied to template arguments.
- **Checks:**
  - [ ] Explicit compile-time constraints (`static_assert`, type traits, or C++20 `requires`) reject invalid template arguments at instantiation time with clear diagnostic messages.
  - [ ] Negative boundary noted (for example, rejecting `bool`, pointers, or non-arithmetic types if inappropriate).
- **Evidence / constraint expression:** `<static_assert / requires clause>`

### AV Rule 104 (*Shall*) — Specialization Ordering

- **Verbatim rule intent (2RDU00001):** A template specialization shall be declared before its use.
- **Checks:**
  - [ ] Either zero explicit/partial specializations exist, **or** every specialization is declared in the same primary header immediately after the primary template before any point of instantiation.
- **Evidence:** `<none / list of specializations>`

### AV Rule 105 (*Should*) — Minimize Context Dependence

- **Verbatim rule intent (2RDU00001):** A template definition's dependence on its instantiation contexts should be minimized.
- **Checks:**
  - [ ] No reliance on unqualified free-function lookup / ADL hooks supplied by callers at instantiation sites.
  - [ ] All dependent operations are self-contained or fully qualified (`std::...`, `rc::...`).
- **Evidence:** `<findings>`

### AV Rule 106 (*Should*) — Pointer-Type Specializations

- **Verbatim rule intent (2RDU00001):** Specializations for pointer types should be made after defining the primary template where appropriate (e.g., to avoid unnecessary code bloat or type-mismatch issues).
- **Checks:**
  - [ ] Applicability assessed: either pointer types are explicitly rejected by AV Rule 103 constraints (N/A by constraint), or pointer-type specialization design and code-size impact are verified.
- **Evidence:** `<N/A (pointers rejected by static_assert) / reviewed>`

---

## 4. Inspection Verdict & Sign-Off

- **Inspection result:** `PASS` / `PARTIAL` (open rework — not an approved deviation) / `FAIL`
  - *Terminology note:* `PARTIAL` follows `standards/STANDARDS_AUDIT.md` (mandatory `Shall` rules pass; `Should` or minor rework items remain open) and never grants a standards deviation. Only explicit owner sign-off adds a row to `standards/ACCEPTED_STANDARDS_DEVIATIONS.md`.
- **Human sign-off (Nathan):** `<Pending / Approved YYYY-MM-DD>`
