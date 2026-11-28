/*******************************************************************************
 *
 * File        : DriveTelemetry.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Decides WHAT the drivetrain logs (keys precomputed, no string building per loop).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.drive;

import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.drive.WheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.ChassisSpeeds;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

/**
 * Drivetrain signals. T4: the RAW wheel measurements (position, speed) and the measured chassis speed are logged
 * again (they had been commented out, which hid wheel speeds that were always zero). Keys are precomputed: no string
 * concatenation per loop (garbage collection pauses on the Control Hub cause loop spikes).
 */
public final class DriveTelemetry
{
    private DriveTelemetry() {}

    private static final String[] WHEEL_NAMES = {"FL", "FR", "RL", "RR"};
    private static final String[] K_POS = new String[4], K_VEL = new String[4], K_VOLT = new String[4], K_AMP = new String[4];

    static
    {
        for (int i = 0; i < 4; i++)
        {
            String p = "Drivetrain/Wheels/" + WHEEL_NAMES[i] + "/";
            K_POS[i] = p + "positionMeters";
            K_VEL[i] = p + "velocityMetersPerSec";
            K_VOLT[i] = p + "appliedVolts";
            K_AMP[i] = p + "statorCurrentAmps";
        }
    }

    public static void logCommanded(RealtimeLogger log, ChassisSpeeds commanded)
    {
        log.log("Drivetrain/Commanded/vxMetersPerSec", commanded.vx);
        log.log("Drivetrain/Commanded/vyMetersPerSec", commanded.vy);
        log.log("Drivetrain/Commanded/omegaRadPerSec", commanded.omega);
    }

    public static void logInputs(RealtimeLogger log, DriveIO.DriveIOInputs inputs)
    {
        logInputs(log, inputs, true);
    }

    /** T4: without motor encoders, wheel position and speed (always 0) are not logged. */
    public static void logInputs(RealtimeLogger log, DriveIO.DriveIOInputs inputs, boolean wheelEncoders)
    {
        log.log("Drivetrain/CurrentPose", inputs.currentPose.toArray());
        log.log("Drivetrain/HeadingDegrees", Math.toDegrees(inputs.currentPose.headingRadians));
        log.log("Drivetrain/Measured/vxMetersPerSec", inputs.measuredSpeeds.vx);
        log.log("Drivetrain/Measured/vyMetersPerSec", inputs.measuredSpeeds.vy);
        log.log("Drivetrain/Measured/omegaRadPerSec", inputs.measuredSpeeds.omega);
        for (int i = 0; i < inputs.wheels.length && i < 4; i++)
        {
            WheelIO.WheelIOInputs w = inputs.wheels[i];
            if (wheelEncoders)
            {
                log.log(K_POS[i], w.positionMeters);
                log.log(K_VEL[i], w.velocityMetersPerSecond);
            }
            log.log(K_VOLT[i], w.appliedVolts);
            log.log(K_AMP[i], w.statorCurrentAmps);
        }
    }
}
