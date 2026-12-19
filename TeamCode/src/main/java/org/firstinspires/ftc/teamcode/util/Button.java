package org.firstinspires.ftc.teamcode.util;

/** Rising-edge detector: pressed() is true only on the loop the button goes down. */
public class Button {
    private boolean last = false;

    public boolean pressed(boolean now) {
        boolean p = now && !last;
        last = now;
        return p;
    }
}
