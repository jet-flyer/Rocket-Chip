# External Resources

This file is a living catalog of outside repos and tools that the project may evaluate or read for reference. An entry is not approval to use it. Adoption follows the policy in `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md`. Section 3 of that policy is a four-question filter for MCU (microcontroller) targets: the tool runs offline on the host, its output meets `standards/CODING_STANDARDS.md`, it uses open formats without a database server, and it has real upstream verification. A tool that fails the filter stays a design reference. The policy already names `nasa/EdsLib`, `nasa/CCDD`, F Prime FPP, and `nasa/CF` as references, so their entries here say "reference".

Status values:

- **evaluate** - look at it for a real use. Nobody has approved it.
- **reference** - read it for ideas. Do not link it into firmware.
- **skipped** - looked at and set aside. The reason is in the entry.

Added 2026-12-13. None was built, run, or tested here unless an entry says so. Fit notes come from the room (Goddard's lists, Duke's book check). Licence is shown where known. "Not checked" means nobody read the licence file.

## Packet codegen and data definitions

- **esa/asn1scc** (https://github.com/esa/asn1scc) - evaluate. ASN.1 (Abstract Syntax Notation One) compiler that makes C encoders and decoders. Strongest lead for the Item 4 packer question (hand-written vs generated). Licence: the compiler is GPL-2+ but has an explicit exception for generated code and the runtime, so firmware does not become GPL. The C runtime has no malloc/free. Encoders write to a caller buffer with a bound check on each write. Not checked: linked size on RP2350, and whether its ACN (ASN.1 Encoding Control Notation) rules can express the 133.0 primary header plus the 301.0 CUC secondary header. It has a small C runtime, so check it against policy filter question 1 before adoption.
- **EDS to SpaceCreator to asn1scc chain** - evaluate (Item 4 option). ESA's SpaceCreator (TASTE toolchain, LGPL-2.1, gitrepos.estec.esa.int/taste/spacecreator) translates EDS (Electronic Data Sheets, 876.0-B-1) data models into ASN.1 plus ACN. Then asn1scc makes fixed-buffer C packers. This keeps EDS as the source of truth and NASA's EdsLib runtime off the vehicle, with no own generator. A demo ran on a SAMV71 (Cortex-M7). Unproven: EDS coverage of the translator, and repo activity, are not confirmed. Nothing is proven on a part as small as the RP2350. Trial one EDS file through it before relying on it. Any generated packer must still pass the 133.0-B-2 header check before it goes into firmware, and the chain must pass the policy filter.
- **nasa/CCDD** (https://github.com/nasa/CCDD) - reference. Command and data dictionary tool with EDS and XTCE (XML Telemetric and Command Exchange, 660.0-B-2) import and export. It is a heavy stack (Java and PostgreSQL), so it is probably too much for this project. Policy section 2.2 and 3: it fails the filter, so it is a design reference only. Note it for the Item 4 Data Services EDS decision. Licence: not checked.
- **lasp/adamant** (https://github.com/lasp/adamant) - reference. Model-driven framework that generates packets. Licence: Apache-2.0. Only licence and activity were checked.

## Ground-side packet tools and mission control

- **lasp/space_packet_parser** (https://github.com/lasp/space_packet_parser) - evaluate. Ground side. Licence: BSD-3. Decodes Space Packets from an XTCE definition. Telemetry decode only.
- **yamcs/pymdb** (https://github.com/yamcs/pymdb) - evaluate. Ground side. Licence: LGPL-3.0. Makes XTCE files from Python. One XTCE file can feed the parser above. The policy (section 1, item 3) already names it for offline 660.0-B-2 XTCE generation.
- **ccsdspy/spac-kit** (https://github.com/ccsdspy/spac-kit) - evaluate. This is the new home of nasa/pyDownlinkParser. A CCSDS packet parser for host-side log or downlink inspection. Licence: not checked.
- **nasa/hermes** (https://github.com/nasa/hermes) - evaluate. JPL's plugin-based command and telemetry framework in VS Code. Possible use: ground-station commanding and bench testing, next to OpenMCT. Licence: not checked.
- **yamcs/yamcs** (https://github.com/yamcs/yamcs) and **OpenC3/cosmos** (https://github.com/OpenC3/cosmos) - reference. Full mission control systems. Yamcs is AGPL-3.0 and needs a Java server (heavy for this ground station). COSMOS uses a non-open-source Builder's License that restricts commercial bundling. Check the terms before shipping it with a product. A COSMOS CFDP plugin is not verified.
- **nasa-jpl/spac-kit-europa-clipper** (https://github.com/nasa-jpl/spac-kit-europa-clipper) - reference. Example of a real mission packet layout. No licence file: read only, no reuse.

## Link security and file transfer

- **nasa/CryptoLib** (https://github.com/nasa/CryptoLib) - reference. C code for the CCSDS Space Data Link Security Protocol (SDLS, 355.0-B-2, with Extended Procedures in 355.1-B-1). Caveat: SDLS covers only TM, TC, AOS, and USLP frames (telemetry, telecommand, Advanced Orbiting Systems, Unified Space Data Link Protocol). It does not cover Proximity-1 (211.0-B-6), which leaves security to higher layers (Annex E). CryptoLib implements only TC, TM, and AOS. If Starcom adds command authentication or encryption over Proximity-1, it goes above the link layer, on the Space Packet payload. Use the repo only as a reference. Licence: not checked.
- **nasa/CF** (https://github.com/nasa/CF) - reference. C code for the CCSDS File Delivery Protocol (CFDP, 727.0-B-5) for cFS (core Flight System). It is tied to cFE and OSAL (core Flight Executive, OS Abstraction Layer), so it is not drop-in. It is a C reference for bulk flight-log downlink. Caveat: COP-P (the Proximity-1 retransmission procedure) already gives reliable delivery, so unacknowledged Class 1 CFDP is the leaner fit and avoids a second retransmission loop on the 256-byte link. Policy section 3 lists it as a design reference, not a flight dependency. A separate whiteboard row, "Possible nasa/CF closure-flag bug", is in `AGENT_WHITEBOARD.md`. Licence: not checked.

## Runtime monitors and fault modeling

- **nasa/ogma** (https://github.com/nasa/ogma) - evaluate. Makes hard real-time, constant-memory C99 runtime monitors (through Copilot) from specs or Mermaid/DOT diagrams. Possible use: flight-safety invariant and fault monitors next to STARS. Licence: not checked.
- **Copilot-Language/copilot** (https://github.com/Copilot-Language/copilot) - reference. Licence: BSD-3. Makes fixed-memory C runtime monitors (the engine under nasa/ogma). Possible later use for safety rules such as "pyro armed only when ...". Specs are written in Haskell.
- **nasa/fmdtools** (https://github.com/nasa/fmdtools) - evaluate. Python fault-modeling and resilience simulator. Possible use: model how faults spread across the distributed boards and the inhibit voter. Licence: not checked.

## Sensor drivers and flight stacks

- **PX4/PX4-Autopilot** (https://github.com/PX4/PX4-Autopilot) - evaluate. Licence: BSD-3. Drivers: icm45686, icm42688p, bmp581, lis3mdl. Written for the PX4 framework. Use as a register and configuration reference, not drop-in.
- **ArduPilot/ardupilot** (https://github.com/ArduPilot/ardupilot) - reference. AP_Baro_BMP581, Invensense v3 IMU driver, EKF, DataFlash logging. Licence: GPL-3.0. Read for ideas, do not copy code.

## Radio test

- **daniestevez/gr-satellites** (https://github.com/daniestevez/gr-satellites) - reference. Licence: GPL-3.0. GNU Radio decoder. Possible independent receive check on a software-defined radio. FSK only (no LoRa). Proximity-1 or USLP framing blocks are not confirmed.

## Skipped

- **pulp-platform croc and carfield** - skipped. ASIC scale, too big for a T8-class FPGA companion. croc is still a good FPGA learning read.
- **nasa-jpl/tasksat** - skipped. Task scheduler, not radio or packets.
- **ESA CCSDS_MO_\* repos** - skipped. Archived. Mission Operations, not this stack.
