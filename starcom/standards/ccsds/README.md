# CCSDS multi-color reference shelf

`shelf.json` (manifest-in-Git) is the authoritative list of Tier 1 CCSDS books and SANA schema artifacts. Raw `.pdf` binaries are **gitignored** (zero PDF redistribution in Git); run `verify_shelf.py --fetch` to populate the local cache from `ccsds.org` with SHA-256 verification. Research notes stay in `starcom/docs/`. Primary non-CCSDS index: [`../README.md`](../README.md).

Last verified against `ccsds.org` and `sanaregistry.org`: `2026-12-28`.

## The 9 official CCSDS book categories

Always defer to the official category descriptions on <https://ccsds.org/publications/ccsdsallpubs/>.

| Color | CCSDS category | Status group | How Starcom uses it | Citation tag |
|---|---|---|---|---|
| **Blue** | Recommended Standards | Normative | Binding requirements (`shall`) | none |
| **Magenta** | Recommended Practices | Normative | Consensus methods and operational practices | none |
| **Orange** | Experimental Specifications | Normative | Experimental technical specifications | none |
| **Green** | Informational Reports | Non-normative (Informative) | Rationale, architecture, and worked examples | `[informative]` |
| **Yellow** | Administrative Records | Non-normative (Informative) | Policy, charter, and process records | `[informative]` |
| **Red** | Draft Standards / Practices | Pre-normative (Draft) | Candidate future standards under agency review | `[draft]` |
| **Pink** | Pink Books / Pink Sheets | Pre-normative (Draft) | Draft revisions to existing Blue or Magenta Books | `[draft]` |
| **White** | Working Drafts | Pre-normative (Draft) | Early working group material not yet released for review | `[draft]` |
| **Silver** | Historical / Superseded | Obsolete | Archived only. Never store or cite Silver Books for new work | Do not cite |

## Normative vs. non-normative vs. pre-normative definitions

- **Normative:** Requirements that a conforming implementation must obey (`shall` clauses and normative annexes in Blue, Magenta, and Orange Books).
- **Non-normative (Informative):** Background rationale, examples, and explanatory text (Green Books, Yellow Books, `NOTE` blocks, and explicitly marked Informative subsections or annexes). Informative sources cannot create or override a normative `shall`, but we evaluate Green Book solutions before writing custom logic.
- **Pre-normative (Draft):** Red, Pink, and White documents under review or revision. Drafts inform upcoming work (such as Lunar Proximity-1 and `235.1-R-1`) and must carry `[draft]` wherever cited.

## Refresh schedule and trigger

Check `ccsds.org` on two triggers:

1. Twice a year after the Spring and Fall CCSDS Technical Meetings.
2. When `CCSDS-All` announcements (<https://mailman.ccsds.org/>) publish a new Blue, Green, Red, or Pink issue in our tracked series.

Run the verification and local-cache fetch script from the repo root:

```
python starcom/standards/ccsds/verify_shelf.py --fetch --check-sana
python starcom/standards/ccsds/verify_shelf.py --require-pdfs --check-urls --check-sana
```

`shelf.json` holds the machine-readable manifest (`schema_version: 2`, `23` Tier 1 books, `0` Silver books, `0` PDFs tracked in Git, plus `SpaceSystem.xsd` in `cache/sana/`). `sana_snapshot.json` provides offline SANA collision checks for CFDP checksum types (`0..15`) and CFDP entity IDs (unmanaged `0..16777215`).

For optional Tier 2 local omnibus indexing of additional non-Silver, non-Yellow CCSDS books outside Git (`tools_external/ccsds_omnibus/`), run:

```
python starcom/standards/ccsds/build_omnibus.py
python starcom/standards/ccsds/navigator/query_ccsds.py --omnibus --search "..."
```

## Stored Blue Books (`starcom/standards/ccsds/`)

| Book | Title | Current issue + cover date | EC / corrigendum | Stored file | Pages | sha256 | Canonical `ccsds.org` URL |
|---|---|---|---|---|---:|---|---|
| `133.0-B-2` | Space Packet Protocol | Issue 2, June 2020 | EC 1 Oct 2020; EC 2 Sep 2024 | `CCSDS-133.0-B-2-EC2.pdf` | 54 | `a7d3acaa7d8af5f306917dff454b69de187855c45a51bb76ac4636fb5b23e34e` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/133x0b2e2.pdf> |
| `211.0-B-6` | Proximity-1 Space Link Protocol—Data Link Layer | Issue 6, July 2020 | EC 1 Sep 2024 | `CCSDS-211.0-B-6-EC1.pdf` | 165 | `59b16ea2ccb85de890c860d17a6116b365448c21fd2a2ceb2a628ea24a5a3720` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/211x0b6e1.pdf> |
| `211.2-B-3` | Proximity-1 Space Link Protocol—Coding and Synchronization Sublayer | Issue 3, October 2019 | none | `CCSDS-211.2-B-3.pdf` | 47 | `e07ab19a7484197b49bc743fb816bd29e8d4584f05e8fb50e2ad261657e3095d` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/211x2b3.pdf> |
| `211.1-B-4` | Proximity-1 Space Link Protocol—Physical Layer | Issue 4, December 2013 | EC 1 Jan 2018 | `CCSDS-211.1-B-4-EC1.pdf` | 36 | `d68682b2371d74a48faffe5f95ddbca85000fb3dd71c72ef31dd5e572f7d7ac0` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/211x1b4e1.pdf> |
| `131.0-B-6` | TM Synchronization and Channel Coding | Issue 6, April 2026 | EC 1 May 2026 | `CCSDS-131.0-B-6-EC1.pdf` | 99 | `1049a52bb74026c0d0e8abbd5bfd40ddc85de5dba1c5a31a9cbe0d408884f957` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/06/131x0b6ec1.pdf> |
| `231.0-B-4` | TC Synchronization and Channel Coding | Issue 4, July 2021 | EC 1 Oct 2024; Cor. 1 Jul 2026 | `CCSDS-231.0-B-4-EC1-Cor1.pdf` | 50 | `187811a1689a998d1806c7747a03d078ac5becb707e59ef3c35c1b1ec1e0b8d9` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2026/07/231x0b4e1c1.pdf> |
| `232.0-B-4` | TC Space Data Link Protocol | Issue 4, October 2021 | Cor. 1 Oct 2023; EC 1 Oct 2024 | `CCSDS-232.0-B-4-EC1-Cor1.pdf` | 136 | `0892557c3f28373498c2e1a9f089cd8a63e46eddff2325c90ff1c39ea6c4d792` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/232x0b4e1c1.pdf> |
| `232.1-B-2` | Communications Operation Procedure-1 | Issue 2, September 2010 | EC 1 Dec 2018; EC 2 Apr 2019; Cor. 1 Apr 2019 | `CCSDS-232.1-B-2-EC2-Cor1.pdf` | 79 | `526d310281fa2a462a05b2db11accce56149e235a438b17ef5528a802698f0ae` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/232x1b2e2c1.pdf> |
| `301.0-B-4` | Time Code Formats | Issue 4, November 2010 | EC 1 Feb 2014 | `CCSDS-301.0-B-4-EC1.pdf` | 43 | `d431183dbe57548dd4384d0e0cc4e8cbd9b14317972355d3012d14e72ab897f5` | <https://ccsds.org/Pubs/301x0b4e1.pdf> |
| `732.1-B-3` | Unified Space Data Link Protocol | Issue 3, June 2024 | EC 1 Oct 2024 | `CCSDS-732.1-B-3-EC1.pdf` | 197 | `3d931ae1b9ffb6a9282fedcc79e619356e61f67729d1e3f9bf433f8e719420ff` | <https://ccsds.org/wp-content/uploads/gravity_forms/5-448e85c647331d9cbaf66c096458bdd5/2025/01/732x1b3e1.pdf> |
| `876.0-B-1` | Spacecraft Onboard Interface Services—XML Specification for Electronic Data Sheets | Issue 1, April 2019 | none | `CCSDS-876.0-B-1.pdf` | 90 | `c6be84699b667ac1130995adab42f8c10bca7d717133529a9d724886e9b63959` | <https://ccsds.org/Pubs/876x0b1.pdf> |
| `727.0-B-5` | CCSDS File Delivery Protocol (CFDP) | Issue 5, July 2020 | EC 1 Sep 2024 | `CCSDS-727.0-B-5-EC1.pdf` | 151 | `8b84c694be2312cd7364b39a8fd053a75c1bd48cb477965841750ec46c13108c` | <https://ccsds.org/Pubs/727x0b5e1.pdf> |
| `660.0-B-2` | XML Telemetric and Command Exchange—Version 1.2 | Issue 2, February 2020 | none | `CCSDS-660.0-B-2.pdf` | 40 | `160c7ac6f40938c5c95b23cd65fbf684fff57230a66d5145eb503b9c39995b64` | <https://ccsds.org/Pubs/660x0b2.pdf> |
| `355.0-B-2` | Space Data Link Security Protocol | Issue 2, July 2022 | none | `CCSDS-355.0-B-2.pdf` | 74 | `86717aedd33886013333054355b92d2d32ffaf84a4a3eb63b7b6ffc6f17d5818` | <https://ccsds.org/Pubs/355x0b2.pdf> |
| `121.0-B-3` | Lossless Data Compression | Issue 3, August 2020 | none | `CCSDS-121.0-B-3.pdf` | 45 | `d09d41b718dcb13e9ef915b2b505edcf490de87f47603b9a85959e7f0d03dfa4` | <https://ccsds.org/Pubs/121x0b3.pdf> |

## Stored Green Books (`[informative]`, `starcom/standards/ccsds/green/`)

| Book | Title | Current issue + cover date | EC / corrigendum | Stored file | Pages | sha256 | Canonical `ccsds.org` URL |
|---|---|---|---|---|---:|---|---|
| `210.0-G-2` | Proximity-1 Space Link Protocol—Rationale, Architecture, and Scenarios | Issue 2, December 2013 | EC 1 Jan 2023 | `green/CCSDS-210.0-G-2-EC1.pdf` | 94 | `703019ea5cb9a877f2e63017aba3b4b25352297929afb2fcb245061c5b569922` | <https://ccsds.org/Pubs/210x0g2e1.pdf> |
| `130.0-G-4` | Overview of Space Communications Protocols | Issue 4, April 2023 | EC 1 Feb 2024 | `green/CCSDS-130.0-G-4-EC1.pdf` | 43 | `5565e0f0fefaa7a48cd24aa084b4a8d9a50dd0f4d54c15962772506714ea9b92` | <https://ccsds.org/Pubs/130x0g4e1.pdf> |
| `870.0-G-1` | Electronic Data Sheets and Dictionary of Terms for Onboard Devices and Components | Issue 1, March 2024 | none | `green/CCSDS-870.0-G-1.pdf` | 117 | `c83be7daf2a0ad6ea43d184a3da8059c2c9988267fc2a7fb722a3e267c5464ec` | <https://ccsds.org/Pubs/870x0g1.pdf> |
| `720.1-G-4` | CCSDS File Delivery Protocol (CFDP)—Part 1: Introduction and Overview | Issue 4, May 2021 | none | `green/CCSDS-720.1-G-4.pdf` | 52 | `7ce36999711b7b20b783f79a7ef00f334b94e09226959da83f29b5a30cea05c2` | <https://ccsds.org/Pubs/720x1g4.pdf> |

## Stored Draft Books (`[draft]`, `starcom/standards/ccsds/drafts/`)

Do not cite drafts as active requirements. Mark every reference to these documents with `[draft]`.

| Book | Title | Date on cover | Color | Stored file | Pages | sha256 | Canonical `ccsds.org` URL |
|---|---|---|---|---|---:|---|---|
| `211.0-P-6.2` | Proximity-1 Space Link Protocol—Data Link Layer | April 2026 | Pink | `drafts/CCSDS-211.0-P-6.2.pdf` | 63 | `855eb9d16c1520f262f822a159a1eb74cffde3de47f6770012b5ccae704d84b2` | <https://ccsds.org/wp-content/uploads/2026/06/211x0p62.pdf> |
| `211.1-P-4.2` | Proximity-1 Space Link Protocol—Physical Layer | April 2026 | Pink | `drafts/CCSDS-211.1-P-4.2.pdf` | 49 | `fdb0cddf228dc0fc1be78090f97b4b617ec0733c92455d79ac4a15319fe7dab7` | <https://ccsds.org/wp-content/uploads/2026/06/211x1p42.pdf> |
| `211.2-P-3.2` | Proximity-1 Space Link Protocol—Coding and Synchronization Sublayer | April 2026 | Pink | `drafts/CCSDS-211.2-P-3.2.pdf` | 49 | `ee8029d6541fb0e89acde2507c5d030dc670cdd5ea9f8679bedd540c611a3f21` | <https://ccsds.org/wp-content/uploads/2026/06/211x2p32.pdf> |
| `235.1-R-1` | Space Communications Session Control | April 2026 | Red | `drafts/CCSDS-235.1-R-1.pdf` | 167 | `74410dee71f33c12bb73be232c22b2a4ad420595be6c4dcc1432942926480289` | <https://ccsds.org/wp-content/uploads/2026/06/235x1r1.pdf> |

## Do-not-cite URLs

| URL | Result |
|---|---|
| `https://ccsds.org/Pubs/131x0b5.pdf` | Serves superseded `131.0-B-5` (Silver) |
| `https://ccsds.org/Pubs/131x0b6.pdf`, `.../131x0b6e1.pdf` | HTTP 404 |
| `https://ccsds.org/Pubs/231x0b4e1.pdf` | Missing July 2026 Cor. 1; use `231x0b4e1c1.pdf` under `wp-content/uploads/` |
| `https://ccsds.org/Pubs/231x0b4e1c1.pdf` | HTTP 404 |
| `https://ccsds.org/Pubs/133x0b2.pdf`, `.../133x0b2e1.pdf` | HTTP 404 |
| `https://ccsds.org/Pubs/211x0b5.pdf`, `https://ccsds.org/Pubs/211x2b2.pdf` | HTTP 404 |
| `https://ccsds.org/publications/blue-books/` | HTTP 404; use `https://ccsds.org/publications/bluebooks/` |
