/*******************************************************************************
 *
 * File        : LogFactory.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Opens the session's WPILOG according to the configuration and
 *               writes the session header (metadata + configuration in effect).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.LyonLib.FIRST.logging.wpilog.AsyncWpilogLogger;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.ConfigLogger;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.NoOpLogger;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.teamcode.config.RobotParams;

import java.io.File;

/**
 * One call per OpMode, in init:
 * <pre>
 *   LogFactory.Session log = LogFactory.open(params, "LogCheck");
 *   ... each loop: log.logger.beginCycle(); ... ; log.logger.flush();
 *   stop(): log.close();
 * </pre>
 * If logging is disabled or the file cannot be created, a NoOpLogger is returned
 * and {@link Session#error} explains why (show it in telemetry): the OpMode keeps
 * running.
 *
 * <p>No FTC SDK import (only LyonLib and RobotParams).
 */
public final class LogFactory
{
    private LogFactory() {}

    public static final class Session
    {
        /** Logger to use everywhere (never null). */
        public final RealtimeLogger logger;
        /** Non-null when a .wpilog file is being written. */
        public final AsyncWpilogLogger file;
        /** Why there is no file, or null. */
        public final String error;

        Session(RealtimeLogger logger, AsyncWpilogLogger file, String error)
        {
            this.logger = logger;
            this.file = file;
            this.error = error;
        }

        public String describe()
        {
            if (file != null) return file.getFile().getPath();
            return "AUCUN JOURNAL (" + error + ")";
        }

        public void close()
        {
            if (file != null) file.close();
        }
    }

    public static Session open(RobotParams params, String sessionName)
    {
        if (!params.logEnabled.value())
        {
            return new Session(new NoOpLogger(), null, "log.enabled=false");
        }
        try
        {
            AsyncWpilogLogger.Options o = new AsyncWpilogLogger.Options();
            o.poseAsDoubleArray = params.logPoseAsDoubleArray.value();
            o.extraHeader = "LyonLib robot=" + params.robotId.get() + " session=" + sessionName;
            AsyncWpilogLogger l = AsyncWpilogLogger.open(new File(params.logDir.get()), sessionName, o);
            l.beginCycle();
            l.metadata("Session", sessionName);
            l.metadata("RobotId", params.robotId.get());
            l.metadata("ConfigFile", params.store.getFile().getPath());
            l.metadata("ConfigCRC32", params.store.checksum());
            l.metadata("CalibDate", params.calibDate.get());
            ConfigLogger.logAll(l, params.store);
            l.event("Session", "ouverture " + sessionName);
            l.flush();
            return new Session(l, l, null);
        }
        catch (Exception e)
        {
            return new Session(new NoOpLogger(), null, e.getClass().getSimpleName() + ": " + e.getMessage());
        }
    }
}
