# Third-party notices

KiLoop's original engine code and self-authored carrier design are covered by the [MIT license](LICENSE). The original MIT notice is unchanged. The public package was extracted from a historically maintained Lab-stage PCB design engine; it does not include private Git history or historical external test checkouts.

## Microchip dsPIC33AK device metadata

Source: Microchip dsPIC33AK-MP DFP 1.6.273, device dsPIC33AK512MPS506. Copyright (c) 2026 Microchip Technology Inc. The DFP declares Apache License 2.0. Its exact [copyright and license notice](LICENSES/Microchip-DFP-1.6.273.txt) and the [full Apache License 2.0](LICENSES/Apache-2.0.txt) are included. The source pack contained no separate NOTICE.

The pin/multiplexing and PPS register/input/output mappings in `pcb/engine/p12_device_dspic33ak512mps506.py` were converted and combined from the device ATDF, EDC metadata and header definitions, then organized in KiLoop's Python structures. `pcb/fixtures/dspic33ak_carrier_arm_e/pps_mapping_arm_e.json` contains derived design metadata. We redistribute the converted Microchip-derived material under Apache-2.0 and identify those changes here; the DFP archive, firmware, vendor header, ATDF and EDC files are not distributed. The source hashes and the public device datasheet are referenced by the model.

## External projects and benchmark inputs

- The MIT-licensed [kicad-happy](https://github.com/aklofas/kicad-happy/tree/6b9767e19979cdef91631573753b1547efdbeab9) checkout (copyright Andrew Klofas) is fetched separately at its pinned revision, not vendored. Its copyright/license remains in that upstream checkout. The KiLoop adapter is not the upstream project.
- Standard KiCad footprints/symbols are used within the board design under the [KiCad library design exception](https://www.kicad.org/libraries/license/). This source tree is not a redistributed KiCad library collection.
- The public third-party example boards and FreeRouting are not redistributed here. Benchmark reports and the input manifest identify their upstream repositories, revisions and applicable project licenses.
