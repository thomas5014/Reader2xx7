# Half assed notes

I pretty much covered everything in [../notes.md](../notes.md)

## Cell protection

What's left to say is that as far as cell protection goes there is pretty much none.
There's a fuse like element between the positive tab and the wire to the pcb, but that's the exstent of that.

Commenting on that actually is that I have managed to get its loose wire to short
on the back of the display when I had desoldered them from the pcb.
The fuse didn't fully blow, but I end having to replace it after having super flacky power.

## Capacity

If you read the other notes.md, you may have wondered what capacity I got from a
supposedly 11 Wh cell well, glad you asked.
The answer to that question would be mid to low 10,000 milli watt hours. ( yes I realize I changed units )
So that's right around 90% battery health, so pretty good.

## System power consumption

If that was ever something you wanted to know is... well it depends:

| State | Current | Power | Run time |
| --- | --- | --- | --- |
| Power as off as far as I can get it | 56 uA / 0.000056 A | 230 uW | theoretical max off life of five and a half years - pretty good |
| System on, backlight and neopixel off | 60-70 mA | 260-270 mW | 34-40 hours of light sleep |
| Backlight full on, neopixel off | 185 mA | 760-770 mW | 12-15 hours |
| Backlight, rp2350 mcu heavy processing | | 800-840 mW | 11 hours - kinda not sure how much of this is a momentary thing to sustained. could be less than what is here |
| Backlight full on, neopixel full on | 215 mA | 880-890 mW | 10-13 hours |
| Backlight, neopixel, haptic full on | 265 mA | 1100 mW | 8-10 hours ( just messing around at this point ) |
| Wireless - wifi | tbd | | |
| Wireless - bluetooth | tbd | | (how about both? nope, only one antenna) |

Not a measurement per se, but for all these rough times estimates I have been low
balling the battery capacity to 2800 mAh and 9000 mWh when its actually closer to
mid 2900 mAh and low mid 10,000 mWh.

## Why not phone batteries?

Why not try using batteries from a phone you may ask ( ok man, you can stop now with these forced questions )

Especially with more recent designs, to get more power out of the limited volume,
there has been made some alterations made so that cells can run up to 4.3v to even 4.5v.
Called LiHV, these cells though they can be used as a stand in for normal cells
have an average voltage of 3.85 - higher than that of lipos.
As a consequence of this fact, if you use it in a system made to expect the less
spicy variaty, you will not reach the markected capacity. They will continue to
charge only up to 4.2 missing out on much of that benefit these cells carry.

**Long explination short:** you can use LiHV cells but label capacities won't be
meet without the switching of the `BQ24074RGTR` for something like the `BQ24078RGTR`.
It's a close swap an replace but I wouldn't blindly do it without at least a bit
of research on it first. Lituim fires can be exciting.
