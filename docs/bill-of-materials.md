# Bill of materials

[View DQ-01 Parts List (PDF)](guides/pdf/Domino-DQ-01-Parts-List-PCB-V1.2B.pdf) for the illustrated component list, quantities and specifications.

- [Shopping list (CSV)](guides/Domino-Shopping-List-PCB-V1.2B.csv) — search terms, vendors and estimated prices.
- [Cost overview](cost-overview.md) — one leg and the full robot.
- [CAD and printed parts](../cad/README.md), [PCB V1.2B files](../hardware/pcb/domino-quadruped-pcb-v1.2b/).
- [All illustrated guides](guides/README.md).

## Power

One 4S LiPo supplies the 6.5 V servo regulator; the LM2596 makes 5 V from 6.5 V. The ESP32 supplies the 3.3 V peripheral rail. Check the specifications and first-use procedure in DQ-01, DQ-03 and DQ-05 before buying or connecting components.

The original parts selection drew on [SpotMicro ESP32 Nitro](https://github.com/Blacksheep909/SpotMicroESP32-Nitro-Fork) and [Michael Kubina's SpotMicroESP32 bill of material](https://github.com/michaelkubina/SpotMicroESP32/#bill-of-material).
