/*******************************************************************************
 *
 * File        : EdgeDetector.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Rising-edge detector for gamepad buttons (true only on the loop where the
 *               button goes from released to pressed).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.utils;

/**
 * Rising-edge detector for buttons ("was just pressed"). Pure Java.
 *
 * <p>Used instead of the SDK's {@code gamepad.xWasPressed()} methods so the code
 * does not depend on a recent SDK version.
 */
public final class EdgeDetector
{
    private boolean last = false;

    /** Returns true only on the loop where {@code pressed} goes from false to true. */
    public boolean rising(boolean pressed)
    {
        boolean edge = pressed && !last;
        last = pressed;
        return edge;
    }
}
