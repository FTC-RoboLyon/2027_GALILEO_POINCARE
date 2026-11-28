/*******************************************************************************
 *
 * File        : ConfigLogger.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Writes the configuration in effect (every parameter, validity, CRC32) into
 *               the log, so each log file says which parameters produced it.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.common;

import org.firstinspires.ftc.LyonLib.FIRST.config.Param;
import org.firstinspires.ftc.LyonLib.FIRST.config.ParamStore;

/**
 * Writes the configuration in effect into the log, so every log file says
 * which parameters produced it. Call at init, and again after any change
 * (accepted calibration) with an event.
 *
 * <p>Signals: Config/&lt;key&gt; (typed value), Config/Valid, Config/CRC32,
 * Config/FileState, Config/ErrorCount. Each problem is an event "Config".
 * Pure Java.
 */
public final class ConfigLogger
{
    private ConfigLogger() {}

    public static void logAll(RealtimeLogger log, ParamStore store)
    {
        for (Param<?> p : store.getParams())
        {
            String key = "Config/" + p.getKey();
            Object v = p.get();
            if (v instanceof Double) log.log(key, (Double) v);
            else if (v instanceof Integer) log.logInt(key, (Integer) v);
            else if (v instanceof Boolean) log.log(key, (Boolean) v);
            else log.log(key, String.valueOf(v));
        }
        log.log("Config/Valid", store.isValid());
        log.log("Config/CRC32", store.checksum());
        log.log("Config/FileState", store.getFileState().name());
        log.logInt("Config/ErrorCount", store.errorCount());
        for (String issue : store.getIssues())
        {
            log.event("Config", issue);
        }
    }
}
