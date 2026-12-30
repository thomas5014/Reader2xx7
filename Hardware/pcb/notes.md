# PCB Notes

Thought I'd mention this first - this is my first designed and printed board
and it has its quirks. Just letting you know in advance.

## Manufacturing method

Idk, the usual one - ( you're the one giving the questions, if you don't know then why write it down!? )

- PCBWay for the board
- Also PCBWay for the pick and place - though something to note is that it took
  like 3 or 4 weeks just for them to get all the compoenets.
  Consider doing that part yourself, though maybe not because someone decided to
  use mostly 0201 SMDs! that dumba** ( ok, that's enough self loathing for this line )

## General feartures / Aspects

- 4 layer - ~1.61 mm total thickness
- FR4 board
- Lead solder - yum
- Black solder mask
- Standard unfilled vias - made the mistake of getting them filled and capped
  first time, expect something like a + $80 to the cost - no via in pad btw
- Roughly 39 x 67 mm

### Stack up composition

| #   | Layer       | Thickness | Use                                                        |
| --- | ----------- | --------- | ---------------------------------------------------------- |
| 1   | Cu          | 0.035 mm  | signal / ground pour                                       |
| 1.5 | prepreg     | 0.10 mm   |                                                            |
| 2   | Cu          | 0.035 mm  | main ground pour                                           |
| 2.5 | core        | 1.45 mm   |                                                            |
| 3   | Cu          | 0.035 mm  | main power pour - vbat / vsys / 3.3v (least to greatest mm^2) |
| 3.5 | prepreg     | 0.10 mm   |                                                            |
| 4   | Cu          | 0.035 mm  | signal / ground pour                                       |

### Components of interest

( numbering only loosely relavent ) [ completely got side tracked for the purpoes of this text ]

| #   | Part      | Chip / interface | Details                                                                                    |
| --- | --------- | ---------------- | ------------------------------------------------------------------------------------------ |
| 1   | Main MCU  | RP2350B          | 48 GPIOs - 2 core ( using arm cores )                                                      |
| 2   | PSRAM     | QSPI interface   | 64 Mbit                                                                                    |
| 3   | NOR flash | QSPI interface   | 128 Mbit                                                                                   |
| 4   | SD socket | SDIO capable     | ~50 MHz max ( stability still in question )                                                |
| 5   | Wireless  | RM2, QSPI (slow) | ~32 MHz, slower wifi 4 + BLE 5.2 ( chose for the preexisting documentation )               |
| 6   | Display   | 16bit parallel   | ~25.8 MHz, main limit is starving the tx fifo ( now, let's all pretend that we know what that means ) |
| 7   | Touch     |                  |                                                                                            |
