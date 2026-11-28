/*******************************************************************************
 *
 * File        : SafetyKit.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : FTC side of the safety layer: builds the SafetyMonitor from the configuration,
 *               detects any operator input, reads the battery voltage.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.safety;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.safety.SafetyMonitor;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * FTC side of the safety layer (T2): builds a SafetyMonitor from the configuration,
 * detects ANY operator input, reads the battery voltage.
 * SDK calls used (all already present in the project): Gamepad fields,
 * hardwareMap.voltageSensor, VoltageSensor.getVoltage().
 */
public final class SafetyKit
{
    private SafetyKit() {}

    /** SafetyMonitor configured from the safety.* keys. */
    public static SafetyMonitor monitor(RobotConfig c, RealtimeLogger log)
    {
        SafetyMonitor.Limits l = new SafetyMonitor.Limits();
        l.maxPower = c.safetyTestMaxPower;
        l.geofenceM = c.safetyGeofenceRadius;
        l.poseJumpM = c.safetyPoseJumpMax;
        l.loopMaxMs = c.safetyLoopMaxMs;
        l.batteryMinRunV = c.safetyBatteryMinRun;
        l.batteryLowHoldS = c.safetyBatteryLowHoldS;
        return new SafetyMonitor(l, log);
    }

    /** True if ANY button is pressed or any stick/trigger exceeds the threshold, on either gamepad. */
    public static boolean anyInput(Gamepad g1, Gamepad g2, double threshold)
    {
        return anyInput(g1, threshold) || anyInput(g2, threshold);
    }

    public static boolean anyInput(Gamepad g, double t)
    {
        if (g == null) return false;
        return g.a || g.b || g.x || g.y
                || g.dpad_up || g.dpad_down || g.dpad_left || g.dpad_right
                || g.left_bumper || g.right_bumper || g.left_stick_button || g.right_stick_button
                || g.start || g.back
                || Math.abs(g.left_stick_x) > t || Math.abs(g.left_stick_y) > t
                || Math.abs(g.right_stick_x) > t || Math.abs(g.right_stick_y) > t
                || g.left_trigger > t || g.right_trigger > t;
    }

    /** Highest hub voltage (0 if none readable). Each read is a hub transaction: call at <= 5 Hz. */
    public static double batteryVoltage(HardwareMap hw)
    {
        double max = 0;
        for (VoltageSensor v : hw.voltageSensor)
        {
            try
            {
                max = Math.max(max, v.getVoltage());
            }
            catch (Exception ignored)
            {
                // a hub that does not answer must not crash the OpMode
            }
        }
        return max;
    }
}
