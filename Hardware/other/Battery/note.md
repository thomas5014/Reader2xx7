###############################
# half assed notes
###############################

I pretty much covered everything in ../note.md

What's left to say is that as far as cell protection goes there is pretty much none
there's a fuse like element between the positive tab and the wire to the pcb, but that's the exstent of that
    commenting on that actually is that I have managed to get its loose wire to short on the back of the display when I had desoldered them from the pcb.
    the fuse didn't fully blow, but I end having to replace it after having super flacky power

If you read the other notes.md, you may have wondered what capacity I got from a supposedly 11wh cell well, glad you asked.
the answer to that question would be mid to low 10,000 milli watt hours. ( yes I realize I changed units ) 
So that's right around 90% battery health, so pretty good.

System power consumption, if that was ever something you wanted to know is... well it depends:
    Power as off as far as I can get it   -> 56uA / 0.000056A. that's a theoretical max off life of five and a half years - pretty good - also since I said power that's 230uw
    system on, backlight and neopixel off -> 60-70ma / 260-270mw. 34-40 hours of light sleep
    backlight full on, neopixel off       -> 185ma / 760-770mw. 12-15 hours
    backlight, rp2350 mcu heavy processing->       / 800-840mw. 11 hours - kinda not sure how much of this is a momentary thing to sustained. could be less than what is here
    backlight full on, neopixel full on   -> 215ma / 880-890mw. 10-13 hours
    backlight, neopixel, haptic full on   -> 265ma / 1100mw. 8-10 hours ( just messing around at this point )
    wireless - wifi                       -> tbd
    wireless - bluetooth                  -> tbd (how about both? nope, only one antenna)
    
    not a measurement per se, but for all these rough times estimates I have been low balling the battery capacity to 2800mah and 9000mwh when its actually closer to mid 2900mah and low mid 10,000wh

Why not try using batteries from a phone you may ask ( ok man, you can stop now with these forced questions )
Especially with more recent designs, to get more power out of the limited volume, there has been made some alterations made so that cells can run up to 4.3v to even 4.5v.
Called lihv, these cells though they can be used as a stand in for normal cells have an average voltage of 3.85 - higher than that of lipos.
As a consequence of this fact, if you use it in a system made to expect the less spicy variaty, you will not reach the markected capacity. they will continue to charge only up to 4.2 missing out on much of that benefit these cells carry.

long explination short: you can use lihv cells but label capacities won't be meet without the switching of the BQ24074RGTR for something like the BQ24078RGTR.
It's a close swap an replace but I wouldn't blindly do it without at least a bit on research first. lituim fires can be exciting.
