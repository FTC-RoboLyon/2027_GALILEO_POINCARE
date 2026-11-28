/*******************************************************************************
 *
 * File        : ConfigLock.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Configuration lock: refuses motion in autonomous/calibration OpModes when
 *               robot.properties is invalid; TeleOp runs with a visible warning.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Configuration lock (safety): an autonomous or calibration OpMode must NOT
 * move the robot when the configuration file is invalid (value out of bounds,
 * unreadable, inconsistent). TeleOps may run, with a visible warning.
 *
 * <p>Usage in init: {@code locked = !ConfigLock.allowMotion(cfg, telemetry, ConfigLock.Kind.AUTONOMOUS);}
 * then do nothing in loop() while locked.
 */
public final class ConfigLock
{
    public enum Kind { TELEOP, AUTONOMOUS, CALIBRATION }

    private ConfigLock() {}

    /** Shows the status; returns false if motion must be refused for this kind of OpMode. */
    public static boolean allowMotion(RobotConfig cfg, Telemetry telemetry, Kind kind)
    {
        telemetry.addLine(cfg.summary());
        for (String w : cfg.warnings) telemetry.addLine("AVERT : " + w); // T2: non-blocking but visible
        if (cfg.valid)
        {
            return true;
        }
        int shown = 0;
        for (String issue : cfg.issues)
        {
            if (issue.startsWith("ERREUR") && shown++ < 4) telemetry.addLine(issue);
        }
        if (kind == Kind.TELEOP)
        {
            telemetry.addLine("ATTENTION : configuration invalide, valeurs par defaut utilisees pour les cles en erreur.");
            return true;
        }
        telemetry.addLine("VERROU : configuration invalide -> aucun mouvement. Corriger " + cfg.filePath + " (voir ConfigCheck).");
        return false;
    }
}
