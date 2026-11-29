# Project rulings, addendum 2026-11-28 (the hailing channel and rate are the boot default)

Written 2026-11-28 (America/Chicago), after `project_rulings.md` and `project_rulings_2026-11-28_duke_addendum.md` were committed. Both are under `docs/plans/`, which freezes on commit (`PROTECTED_FILES.md`), so neither is edited. This file is a second **dated addendum**. The oracle (`tools/stars_prox/book_model.py`) reads the three files in this order: `project_rulings.md`, `project_rulings_2026-11-28_duke_addendum.md`, this file. Same table grammar.

Source: Nathan and Duke, 2026-11-28 (the answer to the open value 'hailing channel and rate', and Duke's reading of Annex C).

## Rulings

| Id | Source | Applies to | Kind | Ruling |
|---|---|---|---|---|
| HC1 | Nathan + Duke, 2026-11-28 | E83, PA1_S80, PA1_S2 | value | The hailing channel and the hailing data rate are the boot default, not a separate number. In 211.0-B-6 Annex C, Hailing_Channel and Hailing_Data_Rate are each one MIB parameter, and Table 6-10 E83 says to reconfigure the transceiver 'back to initial Hail settings'. There is no separate fallback value. 211.0-B-6 6.2.4.15: the hailing channel is the default Physical Layer configuration. 211.1-B-4 3.3.2.3 Note 2: hailing runs at a low data rate. Therefore boot, hailing and the return of E83 and of PA1 (return to hailing) all read one setting: the row of `rc::kRadioConfigTable` that `rc::kDefaultRocketRadioConfig` is. A default that is not a row of the table is a build error (`static_assert` in `src/starcom_adapt/prox/prox_config.h`). No fallback index exists anywhere. The MAC session holds the value (`MacSession::hail_cv`, the S80 revert target); the pump keeps no second copy. This closes the open value 'hailing channel and rate' of the route plan; `Comm_Change_Lifetime` stays open. |

## Citations (a tag of the row must quote this text and cite this ruling)

| Ruling | Row | Quoted text |
|---|---|---|
| HC1 | E83 | Reconfigure caller’s Transceiver back to initial Hail settings as detailed in the SET TRANSMITTER and SET RECEIVER PARAMETERS directives |
| HC1 | PA1_S80 | Reconfigure the transceiver back to the hailing channel and rate |
| HC1 | PA1_S2 | Reconfigure the transceiver back to the hailing channel and rate |

## Decision (Nathan, 2026-11-28)

Nathan 2026-11-28: saved-preset override removed. The hail value is always the boot default (HC1). Flight `boot_starcom_session` no longer seeds the MAC hail value from a persisted or runtime row. If persistence returns, the restored preset is reached by hailing on the default then COMM_CHANGE, not by changing the hail value. Book basis: 211.0-B-6 §6.2.4.15; 211.1-B-4 §3.3.2.3 Note 3; 211.1-B-4 §3.3.2.3.4; Annex C Hailing_Channel and Hailing_Data_Rate are Session static.
