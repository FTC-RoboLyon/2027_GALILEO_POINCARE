/*******************************************************************************
 *
 * File        : Mechanisms.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : List of the mechanisms of THIS robot. The only file to edit when a mechanism is added.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 ******************************************************************************/
package org.firstinspires.ftc.teamcode.mechanisms;

import java.util.ArrayList;
import java.util.List;

/**
 * Registry of the robot's mechanisms. Add one line per mechanism in {@link #create()}; the TeleOp and the
 * competition autonomous pick them up automatically (init, periodic, teleop, stop, logging, error handling).
 * Empty in the base: drivetrain only. See docs/AJOUTER_UN_MECANISME.md.
 */
public final class Mechanisms
{
    private Mechanisms() {}

    /** NEW instances on every call: each OpMode gets its own objects (no state carried over between OpModes). */
    public static List<Mechanism> create()
    {
        List<Mechanism> list = new ArrayList<>();
        // list.add(new Shooter());
        // list.add(new Intake());
        return list;
    }
}
