# Board validation checklist

Execution order roughly as listed. Items 1-8 gate first power-on with
real cells — do not connect a live pack before every one of them is
signed off. Every row gets dated evidence (scope captures, photos, logs)
filed with the row; an unchecked or undated row is a failed gate, not a
skipped one.

| # | Item | Method | Equipment | Acceptance criterion | Status | Date | Notes |
|---|---|---|---|---|---|---|---|
| 1 | Pinout confirmed against schematic | visual + continuity | multimeter, schematic | every board.rs pin matches schematic net | open | | |
| 2 | AFE chain enumerated | logic analyzer on SPI | logic analyzer | correct device count, valid PEC on all reads | open | | |
| 3 | Cell-sum vs pack-divider cross-check | bench supply + meter | bench supply, DMM | divergence within 1% after calibration | open | | |
| 4 | Contactor feedback verified | manual actuation | jumper wires | aux state matches commanded state in all 8 combinations | open | | |
| 5 | Welded detection on bench | short aux contact across | jumper | welded DTC latches, contactor never re-closes | open | | |
| 6 | HVIL loop test | open the loop at each connector | — | HVIL fault within debounce window | open | | |
| 7 | Isolation monitor test | IMD test resistor | test resistor per IMD vendor | fault propagates, correct severity action | open | | |
| 8 | Precharge timing | scope on link voltage | oscilloscope | reaches threshold within window, overlap timing per config | open | | |
| 9 | Pull-in/hold coil thermal | sustained operation | thermal camera / thermocouple | coil temp stable at hold duty over 30 min | open | | |
| 10 | Sleep/wake current | measure draw in sleep | µA-meter | sleep draw within budget (set budget first) | open | | |
| 11 | NVM power-loss-during-write | power cycling rig ×100 cycles | programmable supply | newest valid generation always recovered | open | | |
| 12 | Watchdog bite | hang one task deliberately | debug build with test hook | reset within timeout window, reset-cause logged | open | | |
| 13 | CAN error recovery | bus-off injection | CAN adapter, bus fault injector | recovery without reset, frames resume | open | | |
| 14 | Thermal test at max balancing | all-cells balancing 30 min | thermal camera | temps within limits, no false faults | open | | |
| 15 | Charge end-to-end with real charger | connect charger | Elcon or bench supply | taper detection, termination, no nuisance faults | open | | |
| 16 | Bootloader+app flash deployment | probe-rs flash both ELFs | debugger | device boots app through bootloader jump; note: the app alone no longer boots — it links at 0x08009000 behind the bootloader, so BOTH binaries must be flashed | open | | |
| 17 | Firmware update end-to-end | tools/update_client.py over CAN | CAN adapter | update completes, verify passes, device resets into new app; repeat 20x per reference methodology | open | | |
| 18 | Update power-loss scenarios | cable pull during erase/transfer/verify | programmable supply | device always recovers to update mode, next update succeeds — mirrors reference scenarios 1-3 | open | | |
| 19 | Boot path timing | scope/reset timing | oscilloscope or logic analyzer | boot decision + CRC sweep + jump completes within budget on every reset (validate no perceptible protection gap) | open | | |
| 20 | UDS diagnostic session on bench | manual ISO-TP requests | CAN adapter | DIDs respond, DTC readout matches induced faults, clear-DTC clears | open | | |
