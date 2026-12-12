# Item 4 plan review

- **Date:** 2026-12-12
- **Scope:** `docs/plans/active/ITEM4_BOOK_SUBLAYERS_AND_SPLIT_PLAN_2026-12-10.md` at `main` `89368f0c`, checked against the code, the registers and the CCSDS shelf. Only Step 4.0 is done (`ef6c4599`).
- **File status:** open for more reviews. Nathan asked (2026-12-12) that other reviewers add their reports to this file, so that the findings can be compared and the fixes applied in one place. This is an exception to the "frozen once written" rule in `docs/reports/README.md`. For the same reason the file name has no author (an exception to the `YYYY-MM-DD_<author>_<topic>.md` rule). Each reviewer adds a dated section with their name. Do not edit the section of another reviewer. Record decisions in the Disposition table at the end.

Labels: **[F]** fact (code, register or book read). **[I]** inference (not measured or not verified).

---

## Review 1: Claude (Opus 5.5, Claude Code), 2026-12-12

### Major: decide before Step 4.1

**C-M1. Step 4.2: the J21/D13 mapping cannot keep book meanings on LoRa.**
- [F] D13 was made for the FSK catalog rates (FSK pivot plan, D2/D13). Step 4.2 runs while the link is still LoRa.
- [F] With Rate Table = 1, `Data Rate` holds only powers of two from 1,000 to 2,048,000 b/s (211.0-B-6 §B1.7.10, §B1.7.11). `Carrier Modulation` holds only None, PSK, FSK and QPSK (§B1.7.9). No code fits LoRa.
- [F] Today the catalog index is 4 bits in Mode Select + Scrambler (`src/starcom_adapt/byte_pump.cpp:179-191`).
- [I] An index put into `Data Rate` only moves the misuse to another field.
- [F] D2 puts 2-256 kb/s in the default set (Rate Table = 0). The plan sets Rate Table = 1.
- **Fix:** move J21/D13 to the FSK work (T1-B). If it stays in 4.2, write the exact LoRa mapping and record it as a deviation. Then X38 is not closed.

**C-M2. Step 4.4a: `ms_of_day` alone is not a CDS time code.**
- [F] A CDS T-field has a day segment. A P-field, or metadata, gives the epoch and the segment sizes (301.0-B-4 §3.3.1, §3.3.2). CDS is UTC-based: "the leap second correction must be made" (§3.3.1).
- [F] `ms_of_day` wraps at midnight. The vehicle time is `met_ms`, which counts from mission start or boot (`include/rocketchip/telemetry_state.h:44-62`). UTC is valid only with a time source.
- [F] `TelemetryState` is also used by `ao_logger`, `pcm_frame` and `data_convert`, so it is part of the flash log format. The plan does not say whether it changes.
- **Fix:** see the Time section below. Short form: CUC (301.0-B-4 §3.2) for the on-board clock count, a "correlated" flag, and TAI-based CUC Level 1 for absolute time when a time source exists.

**C-M3. Steps 4.1 and 4.2 put moves and behavior changes into one firmware push each.**
- [F] 4.1 holds the mac/cop1 splits, the new `frame_sublayer`, R-52, R-47 and `SpacePacketEndpoint`. 4.2 drains 1,682 lines of `byte_pump` and also changes directive fields that go on the air.
- [F] `byte_pump`, `copp` and `cmd_sdu` are on the Tier 2 uplink ARM path (`standards/SAFETY_CRITICAL_FILES.md:293`).
- [I] If the bench fails, nobody can tell whether the move or the change caused it.
- **Fix:** split each step into an "a" push (move only, same behavior) and a "b" push (behavior change).

**C-M4. The known command duplicate-guard gap is not in the plan.**
- [F] The uplink command path has no last-sequence or duplicate guard. A COP-P resync can deliver the same ARM twice (`standards/SAFETY_CRITICAL_FILES.md:101`).
- [F] Steps 4.3 (`vehicle_cmd_dispatch`) and 4.4a (new cmd codec) rewrite exactly this code.
- **Fix:** add the guard in one of these steps, or record a deliberate deferral.

### Medium

- **C-D1. XTCE byte-parity test (4.4b) has no oracle.** [F] `yamcs-pymdb` writes XTCE only. It does not decode packets. It is not installed here, and no requirements file lists it. The test needs Yamcs or an XTCE decoder of our own.
- **C-D2. Phase B safety-critical splits (4.6, 4.7).** [F] The "surfaced issues" rule lets fixes into the ESKF and calibration split commits, which breaks "same behavior". Put fixes in a separate push. [F] The build has no LTO. [I] Splitting `eskf.cpp` can stop inlining and change Core 0 timing. Compare ESKF step time and the `.map` file before and after.
- **C-D3. R-47 `kCoppHold = 256` has no source.** Take it from the maximum frame data length in the MIB. FSK frames come next.
- **C-D4. New files need safety rows.** The plan keeps `firmware_paths.txt` and `SAFETY_CRITICAL_FILES.md` in sync, but does not say that new files get hazard and tier rows (`prox_link_session`, `frame_sublayer`, `rc_sdu_codecs`, `vehicle_cmd_dispatch`).

### Minor

- Baseline line says `b47bacf8`. `main` is at `89368f0c`.
- `AGENT_WHITEBOARD.md:52` still lists "RCOS / calibration wizard split" as after-pivot work. Step 4.5b pulls it forward.
- `docs/PROJECT_STATUS.md:16` still lists `WORKING_HERE.md` as pending.
- APID reuse: `0x004` goes from legacy `NavWithConfig` to `CmdAck`, and `0x003` from `CmdAck` to `Cmd`. Update the APID table in `starcom/docs/CONFORMANCE.md` and the host scripts that read APIDs.
- R-52 needs one owner for VE(S) (PLCW, MAC P-frames, expedited SDUs). Between 4.1 and 4.2, P-frame wrap is in both `frame_sublayer` and `byte_pump`. Say how 4.1 handles that.
- The ID `J21` is defined only in this plan.

### Time: the time rule and CCSDS time sync

**Owner rule (Nathan, 2026-12-12).** Internal time follows the time standard that aerospace uses. Local time is a display conversion only, the same as imperial units over SI. GPS is not on every build, so the rule must work without GPS. Other sources: GCS internet time when present. Durations (MET, boot ms, timers) stay monotonic counts.

**What TAI is.**
- [F] TAI (International Atomic Time) is the continuous time scale made from a large set of atomic clocks (BIPM). It has no leap seconds, so it never jumps or repeats.
- [F] UTC = TAI minus the leap seconds added since 1972 (301.0-B-4 Annex D: T = U + L). UTC is TAI adjusted to follow the Earth's rotation, for civil use.
- [I, from memory, not checked against IERS Bulletin C] Today TAI - UTC = 37 s (last leap second at the end of 2016). GPS time = TAI - 19 s, a fixed offset, so GPS time is also continuous.

**What CCSDS says.**
- [F] 211.0-B-6 §5 gives two timing services. (1) Time tag collection and correlation: capture time tags of frames and correlate them (§5.2 M, §5.3 O). The reference point is "defined by the enterprise" (§5.2.4). (2) Time distribution (§5.4): the initiator sends a TIME DISTRIBUTION directive with the enterprise time, its sender path delay and, if used, one-way light time. The time is formatted as CUC (§5.4.2 c). The responder sets its clock and can add the delays.
- [F] 301.0-B-4 CUC (§3.2.1): a count of seconds from an epoch. Level 1 is 1958-01-01 TAI, "not UTC-based", with no leap seconds. Level 2 has an agency-defined epoch (§3.2.2). The code "shall increase monotonically without reversion".
- [F] 301.0-B-4 CDS (§3.3): day count + ms of day (+ optional sub-ms). UTC-based. Level 2 allows an agency epoch. Annex D: TAI = UTC + accumulated leap seconds.
- [F] The Starcom core has no timing services. `CONFORMANCE.md` DLL-55 to DLL-60 are Gaps (register X22-X26).

**The standard practice.**
- [F] The CCSDS-recommended on-board code is CUC Level 1: seconds since 1958-01-01 TAI (301.0-B-4 §3.2.1). Prox-1 time distribution uses CUC (211.0-B-6 §5.4.2). CDS (UTC) is the book's code for UTC presentation (301.0-B-4 Annex D).
- [I] The usual spacecraft model: the vehicle keeps a free-running clock count. Time tags and a correlation map that count to TAI. UTC is made on the ground for display. This works with no GPS on the vehicle. 211.0-B-6 §5.2-5.3 (time tag collection and correlation) and §5.4 (time distribution) are the Prox-1 tools for this model.

**Proposed rule (for Nathan's OK).**
1. On board: one monotonic clock count from boot. MET is a view of it. Carry it as CUC (Level 2, agency epoch = boot, per 301.0-B-4 §3.2.2).
2. Absolute time = clock count + a correlation offset to TAI. Correlation sources, in order: GPS on the vehicle (GPS time + 19 s); Prox-1 TIME DISTRIBUTION from the station (the station has GPS or GCS internet time); ground correlation after the flight from time tags.
3. Absolute time on the wire and in the log: CUC Level 1 (TAI). With no correlation, send a "not correlated" flag. The clock count stays valid.
4. UTC and local time: display only, made at the GCS or the dashboard. The leap-second count is kept in one place.

Constants [I, own arithmetic, not checked in a book]: 1958-01-01 TAI to the GPS epoch (1980-01-06 00:00:19 TAI) is 694,656,019 s, so TAI CUC seconds = GPS seconds since its epoch + 694,656,019. That is fixed and needs no leap table. Only the UTC display needs the leap-second count. The GPS nav message broadcasts it. With no GPS and no internet, the display uses a hard-coded table (today 37 s) that must be updated when IERS announces a leap second.

Leap risk is low [I]: no leap second since the end of 2016. A GPS receiver gives correct UTC only after it has the leap count from the nav message [I, not checked on the MT3333]. GPS time itself does not need the leap count.

**What the code does now.**
- [F] Vehicle T-minus uses GPS UTC seconds of day (`src/active_objects/ao_telemetry.cpp:793-830`). The scale is right, but it has no date and wraps at midnight, the same problem as C-M2.
- [F] The station dashboard converts UTC to local with `tz_offset_min` for display only (`src/cli/rc_os_dashboard.cpp:457-459`). This fits the rule.
- [F] Host scripts that stamp naive local time: `scripts/baseline_lora.py:38,323`, `scripts/cla_collect.py:247,473`, `scripts/generate_fpft.py:300`, `scripts/radio_link_bench.py:448,3300`, `scripts/soak_two_board.py:77`. `scripts/ci/pre_push_gate.py:1295,1399` writes local time with its offset (not ambiguous, but not UTC). `scripts/config_wizard/core/cfg_emitter.py:116` and `tools/recency_audit.py` already use UTC.
- [I] This was a quick grep, not a full sweep. Host-tool log stamps are not on-board time; under the proposed rule they would write UTC with a `Z`, never naive local time. The root whiteboard row "Time rule: internal time follows the aerospace standard" tracks the full sweep. The Starcom whiteboard row "Prox-1 timing services and time correlation" tracks the book work.

---

## Disposition

One row per finding. Add the IDs from other reviews. Fill "Decision" and "Fixed in" as items close.

| ID | Raised by | Same as | Decision | Fixed in |
|---|---|---|---|---|
| C-M1 | Claude | | | |
| C-M2 | Claude | | | |
| C-M3 | Claude | | | |
| C-M4 | Claude | | | |
| C-D1 | Claude | | | |
| C-D2 | Claude | | | |
| C-D3 | Claude | | | |
| C-D4 | Claude | | | |
| Time rule (proposed 1-4) | Claude | | | |
