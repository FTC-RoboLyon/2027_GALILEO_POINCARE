/*******************************************************************************
 *
 * File        : GeneralTelemetry.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Logs the general robot signals (match phase, battery, gamepads) under "General/".
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

/**
 * Decides WHAT to log for the robot in general (the keys and which fields),
 * under the "General/" group. Same shape as {@link org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTelemetry}
 * but on the teamcode side, since it reads {@link Gamepad} (FTC SDK).
 *
 * <p>The log timestamp / systemTime entry is already written by the WPILOG
 * logger, so it is not duplicated here.
 */
public final class GeneralTelemetry
{
    private GeneralTelemetry() {}

    /** Match phase, declared by each OpMode (no static isAutonomous in FTC). */
    public enum MatchPhase
    {
        AUTONOMOUS,
        TELEOP
    }

    public static void logMatch(RealtimeLogger log, MatchPhase phase, double batteryVolts)
    {
        log.log("General/Mode", phase.name());
        log.log("General/Autonomous", phase == MatchPhase.AUTONOMOUS);
        log.log("General/BatteryVolts", batteryVolts);
    }

    public static void logGamepad(RealtimeLogger log, String name, Gamepad gamepad)
    {
        if (gamepad == null)
        {
            return;
        }

        String prefix = "General/" + name + "/";

        // Sticks + triggers
        log.log(prefix + "leftStickX", (double) gamepad.left_stick_x);
        log.log(prefix + "leftStickY", (double) gamepad.left_stick_y);
        log.log(prefix + "rightStickX", (double) gamepad.right_stick_x);
        log.log(prefix + "rightStickY", (double) gamepad.right_stick_y);
        log.log(prefix + "leftTrigger", (double) gamepad.left_trigger);
        log.log(prefix + "rightTrigger", (double) gamepad.right_trigger);

        // Face buttons
        log.log(prefix + "a", gamepad.a);
        log.log(prefix + "b", gamepad.b);
        log.log(prefix + "x", gamepad.x);
        log.log(prefix + "y", gamepad.y);

        // D-pad
        log.log(prefix + "dpadUp", gamepad.dpad_up);
        log.log(prefix + "dpadDown", gamepad.dpad_down);
        log.log(prefix + "dpadLeft", gamepad.dpad_left);
        log.log(prefix + "dpadRight", gamepad.dpad_right);

        // Bumpers + stick clicks + menu buttons
        log.log(prefix + "leftBumper", gamepad.left_bumper);
        log.log(prefix + "rightBumper", gamepad.right_bumper);
        log.log(prefix + "leftStickButton", gamepad.left_stick_button);
        log.log(prefix + "rightStickButton", gamepad.right_stick_button);
        log.log(prefix + "start", gamepad.start);
        log.log(prefix + "back", gamepad.back);
    }
}