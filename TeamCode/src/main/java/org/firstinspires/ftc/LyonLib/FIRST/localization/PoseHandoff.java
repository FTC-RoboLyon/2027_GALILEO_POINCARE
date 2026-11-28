/*******************************************************************************
 *
 * File        : PoseHandoff.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Hands the END pose of the AUTONOMOUS over to the TELEOP (field-centric driving):
 *               same app process, static memory, limited validity in time.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.localization;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * Static mailbox between the autonomous and the TeleOp OpModes. Both run in the same Robot Controller process, so a
 * static field survives the OpMode switch (it does not survive an app restart, which is the desired behaviour).
 *
 * <p>The pose is only accepted if it is younger than teleop.autoPoseMaxAgeS (120 s): a stale pose from an earlier
 * run would make field-centric driving start rotated.</p>
 */
public final class PoseHandoff
{
    private static Pose2d pose = null;
    private static long stampNs = 0;
    private static String source = "";

    private PoseHandoff() {}

    /** Called on EVERY loop of the autonomous (the last value is the end pose, even on STOP). */
    public static synchronized void store(Pose2d p, String from)
    {
        pose = p.copy();
        stampNs = System.nanoTime();
        source = from;
    }

    /** Stored pose if it is younger than maxAgeS seconds, otherwise null. */
    public static synchronized Pose2d take(double maxAgeS)
    {
        if (pose == null) return null;
        if ((System.nanoTime() - stampNs) * 1e-9 > maxAgeS) return null;
        return pose.copy();
    }

    public static synchronized double ageS() { return pose == null ? Double.NaN : (System.nanoTime() - stampNs) * 1e-9; }
    public static synchronized String source() { return source; }
    public static synchronized void clear() { pose = null; }
}
