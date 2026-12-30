#######################################################
#   PCB Notes  --  
#######################################################

thought I'd mention this first - this is my first designed and printed board 
and it has its quirks. just letting you know in advance.

Manufacturing method:
    Idk, the usual one - ( you're the one giving the questions, if you don't know then why write it down!? )
    pcbway for the board
    Also pcbway for the pick and place - though something to note is that it took like 3 or 4 weeks just for them to get all the compoenets
    consider doing that part yourself, though maybe not because someone decided to use mostly 0201 smds! that dumba** ( ok, that's enough self loathing for this line )

General feartures / Aspects:
    
    4 layer - ~1.61 mm total thickness
    stack up composition:
        
        1.   0.035 mm Cu - signal / ground pour
          1.5  0.10 mm prepreg  
        2.   0.035 mm Cu - main ground pour
          2.5  1.45 mm core
        3.   0.035 mm Cu - main power pour - vbat / vsys / 3.3v (least to greatest mm^2)
          3.5  0.10 mm prepreg
        4.   0.035 mm Cu - signal / ground pour
    
    components of interest: ( numbering only loosely relavent ) [ completely got side tracked for the purpoes of this text ]
        
        1.  Main mcu  - rp2350B - 48 gpios - 2 core ( using arm cores )
        2.  Psram     - qspi interface - 64 mbit
        3.  Nor Flash - qspi interface - 128mbit
        4.  Sd socket - sdio capable   - ~50mhz max ( stability still in question )
        5.  Wireless  - rm2 qspi(slow) - ~32mhz, slower wifi 4 + blte 5.2 ( chose for the preexisting documentation )
        6.  Display   - 16bit parallel - ~25.8 MHz, main limit is starving the tx fifo ( now, let's all pretend that we know what that means )
        7.  Touch     - 
    
    FR4 board
    lead solder - yum
    black solder mask
    standard unfilled vias - made the mistake of getting them filled and capped first time, expect something like a + $80 to the cost - no via in pad btw
    roughly 39 x 67 mm

    
