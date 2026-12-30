#############################################################
# Notes on the other stuff this preoject is made up of --
#############################################################

Display panel:
    This is effectively the heart(or i guess face) of the project
    Source:
        Buydisplay / east rising
        it's the 4.3 inc-- what the hell, where's the listing!? - well shit
    Info:
        whatever - the driver is nt35510
        there is a cst3240 i2c capacitive touch panel glued to the front
        350 nits
        480 x 800 pixels - technically 800p but.. more like 480p
        16bit parallel interface
    Notes:
        the ribbon is delicate and if you abuse it too much there can be interesting graphical artifacts that can appear - I'm on the third one and i'm fucked if there is never to be any more :(

Metal Insert:
    Basic Info:
        0.6 mm galvanized steel plate
        ~ 83 x 64 mm - get larger if you are cutting it out yourself
        45 degree chamfers if not sharper on the top face - leaves more sureface area for glue
        ~ 3.18 mm deep chamfers on the four corners
        Why? the plate is to lessen the amount of twisting the display and case with experience
    Random not helpful info:
        The plate I used came from the case of a 2002 cd rom drive left on a hillside in a random park - just wanted to write that down
    Tips for glue up:
        Rough up edges and surfaces which will be glued with 60 git sand paper
        To furhter improve the joint, go in with a utility blade and cross-hatch engrave those same places
        The metal should have good texture for the epoxy to stick
        Sometimes adding tape can help align the edges and prevent too much spilling of the glue - though i would peal it up to remove the spill out and then put it back
        The whole process if fiddly
        I recommend to dry fit it several times before finally fitting the plate
    Possible sources:
        I'm going to do the annoying thing and just say: "look it up, idk" - amazon and ebay ( easiest ) 
        0.5 mm thick steel is fine as well
        Other materials are also viable but my personal rational for using steel was to resist the tortional strain, which the case is weak to
        You can also consider looking for services to do it for you ( pcbway, jlccnc, send-cut-send come to mind )
    Other notes:
        The reason this doesn't extend further is to maintain clearnance to the wireless module and to not intersect with my strangely placed nor flash
        As a design this one is... functional but getting the fit right is a pain
        rescraping of the mating surfaces on the printed part of the case may also be neccessary so it does not sit proud with glue added

Epoxy / Glue:
    Purpose:
        Attaching the metal backplate
    Type:
        Something compliant - ca could maybe work, but it's very britle
        I used: J-B Weld 50139 - it sets quick, so you might want something else for ease of use
        you need decent surface roughness otherwise you can just peal it off
        I wouldn't abandon other alternatives, you can look into other pliable glues which can bond metal to plastic ( yes I'm it your problem )
    The other option:
        you could just forgo the metal insert, then you don't need the glue

Double sided tape:
    Notes / guidelines:
        It needs to be thin (0.17mm)- I designed in very little space for it, so it should be able to squish
        And very sticky
        3M is a good start to looking for one
    Type:
        I used 3M's 9495LE, it works ( "wow, I hope so. if made me waste all this time, it better be good!" )
    Application: - oh god
        Everywherey the screen clip contacts the lcd panel - sides and back metal shell and the area directly next to that metal on the back of the glass - carefull not to scratch the black coating
        A very small section is placed behind the side button - between the case and itself
        I will put some images to help - trust

The Button: 
    Random not useful:
        you have legs, use them
        walk outside and find a blood glocose tester
        take it apart, extract the the circuit board, and desolder the 5x5x1.3mm buttons
        make sure it has decent resistance to the clip, now you have a button
        done
    Criteria:
        Dimensions - 5mm x 5mm x ~1.4mm tall
        high press force before click - don't want accidental clicking
    Type:
        fill in later bro

The battery:
    Dimensions:
        ~68 mm x ~70 mm x 4.7-8 mm lithium ion pouch cell
    Capacity:
        2700-2800mah - 10wh range
    Volatge: ( average ) [ not max, which is 4.2v btw ]
        3.7v
    Source: ( I'm sorry )
        I got it from a macbook, which one? I'm not sure idk 2009 macbook pro - there were six
        the cell as it turns out is a 11wh 3.7v 505771n - the dimension may still work, not sure
        I guess worse case you could use a bunch of small pouch cells from a vape in parallel
         
Wiring:
    30awg wire wrap wire for the side button and the battery ntc
    18-22awg for the battery
    There isn't much space so the battery wires have to be pretty direct 
