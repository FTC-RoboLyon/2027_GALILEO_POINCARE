/*******************************************************************************
 *
 * File        : RealtimeLogger.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Logging contract used by all LyonLib and teamcode code (values, poses, events,
 *               cycle boundaries). Backends: AsyncWpilogLogger, CsvFileLogger, NoOpLogger.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.common;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * Logging contract used by all LyonLib code. Existing implementations
 * (NoOpLogger, AsyncWpilogLogger, CsvFileLogger) keep working unchanged: the
 * methods added in T-LOG all have a default implementation.
 */
public interface RealtimeLogger
{
    void log(String key, double value);

    void log(String key, boolean value);

    void log(String key, double[] values);

    void log(String key, String value);

    /** Optional: force-push buffered values. Most backends auto-publish. */
    default void flush() {}

    // ---- Added in T-LOG (defaults keep old backends compatible) ----

    /** Integer value (counters, ticks, trial number). Named logInt to avoid int->long overload surprises. */
    default void logInt(String key, long value)
    {
        log(key, (double) value);
    }

    /** Field pose (meters, radians). */
    default void logPose(String key, double xMeters, double yMeters, double headingRadians)
    {
        log(key, new double[] {xMeters, yMeters, headingRadians});
    }

    default void logPose(String key, Pose2d pose)
    {
        logPose(key, pose.xMeters, pose.yMeters, pose.headingRadians);
    }

    /**
     * Discrete event (state change, emergency stop, rejected value, calibration
     * accepted/refused, trial start/end...). Category = short word, no '/'.
     */
    default void event(String category, String message)
    {
        log("Events/" + category, message);
    }

    /**
     * Marks the start of a control cycle: every value logged until the next
     * flush() gets the same timestamp. Optional (otherwise: time of the first
     * value logged in the cycle).
     */
    default void beginCycle() {}
}
