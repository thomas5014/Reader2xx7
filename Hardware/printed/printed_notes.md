# Printed Notes

The whole design is a bit of a mess materials and post-processing wise. sry

## Main Parts

### Case

- **Material:** ABS - I used ABS Plus from Esun (Purple)
- **Settings:**
    - 0.08 mm layer height
    - supports off
    - 3 wall loops
    - 40% infill ( this is to prevent outward surfaces from being pulled in by regions or increased thickness )
    - xy-shinkage 99.5% ( can vary - if too small, display panel will get bowed) [ I mean is the percent value isn't small enough ]
    - as for speeds - whatever yeilds the most precise result. I'll share what I used but they won't always be transferable
    - you need a heated chamber for this, ABS loves to warp up and ruin your dimensional accuracy
- **Post print prep:**
    - break off supports by placeholder
    - placeholder

> **IMPORTANT!** - if you are doing the metal insert variant that is:
> you need to add a pause right before the insert overhang, so yo can add that PETG part.
> The command depends - on Klipper it's `PAUSE`, `M0` is the usual, I'd just check.

### Screen Clip

- **Material:** PC - Polymaker's PolyMax polycarbonate (Black)
- **Settings:**
    - 0.08 or 0.12 mm layer height ( goldfish brain aint helping me today )
    - slow - make of that however you can
    - three perimeters
- **Post print prep:**
    - remove supports
    - scrape / cut surface clean
    - test fitment on display panels and placeholder
- **Tape on:**
    - placeholder
- **Notes:**
    - placeholder

### Side Button

- **Material:** PC - Polymaker's PolyMax polycarbonate (Black)
- **Settings:**
    - 0.08 mm layer height
- **Post print prep:**
    - placeholder

### Light Pipe

- **Material:** PC - Polymaker's PolyLight polycarbonate (Clear)
- **Procedure:**
    1. get a 20 cm segment of the filament
    2. constrain one end
    3. gently heat middle and pull, you want the strand to neck in as smooth of a taper as you can get
    4. cut at thinest portion and pick more gradual of the two ends
    5. pull through light hole in case next to USB-C port from inside. insure tight interference without spliting the layers of the case
    6. cut the outward end of the filament flush to the case and cut the inside end to a 30-40 degree angle facing down to where the neopixel will sit

## Helper Parts

### Insert Overhang Support

- **Material:** PETG - Elegoo Rapid PETG (Yellow)
- **Settings:**
    - 0.08 mm layer height
    - enough top and bottom layers to not have infill ( shouldn't be that much, if you even need to change anything)
    - Three perimeters
    - nothing too special, the top surface should be relatively smooth - don't want the nozzle to catch on it
- **Notes:**
    - xy fit don't matter much, just need it to stay in place for the ABS to be printed overtop of it
    - preheat on bed next to case as it prints. it may get wider so you might need to trim the sides so it can fit between the inner sides of the case

### Insert Glue-up Flexure

- **Material:** PETG - Elegoo Rapid PETG (Yellow)
- **Settings:**
    - 0.2 mm layer height
    - 10-15% infill
    - three perimeters
- **Notes:**
    - this is just a special low tension clamp, does not have to be very high precision
