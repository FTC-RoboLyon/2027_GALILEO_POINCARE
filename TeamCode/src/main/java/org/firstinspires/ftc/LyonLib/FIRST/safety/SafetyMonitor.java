/*******************************************************************************
 *
 * File        : SafetyMonitor.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Safety supervisor for every AUTOMATIC motion (calibrations, autonomous):
 *               power cap, max duration, abort on operator input, geofence, pose jump,
 *               sensor fault, loop overrun, low battery.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.safety;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

import java.util.Locale;

/**
 * Usage (one automatic motion = one "segment"):
 * <pre>
 *   String why = monitor.precheck(batteryV, minCalibV);   // null = OK to start
 *   monitor.startSegment("spin", maxDurationS, now, x, y); // state ARMING
 *   each loop: monitor.update(now, anyOperatorInput, poseValid, x, y, sensorOk, loopMs, batteryV);
 *              if (monitor.isActive()) motor.setPower(monitor.clampPower(p)); else stopMotors();
 *   monitor.endSegment("termine");
 * </pre>
 *
 * <h2>States</h2>
 * IDLE -> ARMING (segment started, waiting for every operator input to be released:
 * the button that launched the test must not abort it) -> ACTIVE -> TRIPPED (latched
 * until the OpMode restarts) or back to IDLE (normal end).
 * Motors may be driven ONLY while {@link #isActive()}.
 *
 * <h2>Trips (any one stops the motion, reason logged)</h2>
 * operator input (button or stick/trigger above threshold), segment duration,
 * distance from the segment start (geofence), pose jump in one cycle, sensor not
 * ready, loop period above the limit, battery below the minimum for longer than
 * the hold time (short dips under acceleration are tolerated).
 *
 * <p>Logs: Safety/State, Safety/Reason, Safety/SegmentS, Safety/DistanceM,
 * Safety/PowerCap, events "Safety" (start/end) and "EStop" (trip with values).
 * Pure Java 8. Single thread.
 */
public final class SafetyMonitor
{
    public enum State { IDLE, ARMING, ACTIVE, TRIPPED }

    /** Limits, normally built from the configuration (safety.*). */
    public static final class Limits
    {
        public double maxPower = 0.30;
        public double geofenceM = 3.0;
        public double poseJumpM = 0.10;
        public double loopMaxMs = 100.0;
        public double batteryMinRunV = 12.0;
        public double batteryLowHoldS = 1.0;
        public double sensorFaultHoldS = 0.2; // F2: one single "not ready" sensor reading no longer trips; it must last this long (s)
        /**
         * C1 (competition build): REPORT-ONLY mode. Every condition that would trip is recorded as a WARNING (logged,
         * counted, shown by the OpMode) but the motion is NOT stopped and the state never becomes TRIPPED. Arming does
         * not wait for the operator to release the buttons. Rationale: in a match an automatic stop loses the whole
         * autonomous, while the driver can always stop the robot with the Driver Station STOP button. The power cap
         * (clampPower) still applies. false = protective behaviour of the test/calibration OpModes.
         */
        public boolean reportOnly = false;
    }

    private final Limits limits;
    private final RealtimeLogger log;

    private State state = State.IDLE;
    private String reason = "";
    private String segment = "";
    private double segmentStartS, segmentMaxS;
    private double startX, startY;
    private boolean havePrevPose = false;
    private double prevX, prevY;
    private double batteryLowSinceS = -1;
    private double sensorBadSinceS = -1;
    private double lastElapsedS = 0, lastDistanceM = 0;
    private int warningCount = 0;           // C1: conditions recorded in report-only mode
    private String lastWarning = "", lastWarningCode = "";

    public SafetyMonitor(Limits limits, RealtimeLogger log)
    {
        this.limits = limits;
        this.log = log;
    }

    /** Checks done BEFORE starting: returns null if OK, otherwise why it is refused. */
    public String precheck(double batteryV, double minBatteryV)
    {
        if (state == State.TRIPPED) return "arret de securite deja declenche (" + reason + ") : relancer l'OpMode";
        if (batteryV > 0 && batteryV < minBatteryV)
        {
            return String.format(Locale.ROOT, "batterie %.2f V < %.2f V", batteryV, minBatteryV);
        }
        return null;
    }

    public void startSegment(String name, double maxDurationS, double nowS, double x, double y)
    {
        if (state == State.TRIPPED) return; // latched
        segment = name;
        segmentStartS = nowS;
        segmentMaxS = maxDurationS;
        startX = x;
        startY = y;
        havePrevPose = false;
        batteryLowSinceS = -1;
        sensorBadSinceS = -1;
        state = State.ARMING;
        reason = "";
        log.event("Safety", String.format(Locale.ROOT, "debut segment %s (duree max %.1f s, puissance max %.2f)",
                name, maxDurationS, limits.maxPower));
    }

    /** Call EVERY loop while a segment is running. poseValid=false skips geofence and jump checks. */
    public void update(double nowS, boolean anyOperatorInput, boolean poseValid, double x, double y,
                       boolean sensorOk, double loopMs, double batteryV)
    {
        if (state == State.ARMING && (!anyOperatorInput || limits.reportOnly))
        {
            state = State.ACTIVE;
            log.event("Safety", "segment " + segment + " actif (commandes relachees)");
        }
        if (state == State.ACTIVE)
        {
            lastElapsedS = nowS - segmentStartS;
            lastDistanceM = poseValid ? Math.hypot(x - startX, y - startY) : 0;
            double jump = (poseValid && havePrevPose) ? Math.hypot(x - prevX, y - prevY) : 0;

            if (!sensorOk) { if (sensorBadSinceS < 0) sensorBadSinceS = nowS; }
            else sensorBadSinceS = -1;
            if (batteryV > 0 && batteryV < limits.batteryMinRunV)
            {
                if (batteryLowSinceS < 0) batteryLowSinceS = nowS;
            }
            else
            {
                batteryLowSinceS = -1;
            }

            if (anyOperatorInput) trip("ARRET MANETTE", "commande operateur pendant le mouvement");
            else if (lastElapsedS > segmentMaxS) trip("DUREE MAX", String.format(Locale.ROOT, "%.2f s > %.2f s", lastElapsedS, segmentMaxS));
            else if (lastDistanceM > limits.geofenceM) trip("ZONE", String.format(Locale.ROOT, "%.2f m > %.2f m du depart", lastDistanceM, limits.geofenceM));
            else if (jump > limits.poseJumpM) trip("SAUT DE POSE", String.format(Locale.ROOT, "%.3f m en une boucle > %.3f m", jump, limits.poseJumpM));
            else if (!sensorOk && sensorBadSinceS >= 0 && nowS - sensorBadSinceS >= limits.sensorFaultHoldS)
                trip("CAPTEUR", String.format(Locale.ROOT, "capteur non pret depuis %.2f s", nowS - sensorBadSinceS));
            else if (loopMs > limits.loopMaxMs) trip("BOUCLE", String.format(Locale.ROOT, "%.1f ms > %.1f ms", loopMs, limits.loopMaxMs));
            else if (batteryLowSinceS >= 0 && nowS - batteryLowSinceS > limits.batteryLowHoldS)
                trip("BATTERIE", String.format(Locale.ROOT, "%.2f V < %.2f V depuis %.1f s", batteryV, limits.batteryMinRunV, nowS - batteryLowSinceS));
        }
        if (poseValid)
        {
            prevX = x;
            prevY = y;
            havePrevPose = true;
        }
        logState();
    }

    /**
     * T2.1 (N15): logs the state. update() calls it; the OpMode must also call it on every loop
     * OUTSIDE a segment, so that IDLE and TRIPPED appear in the log.
     */
    public void logState()
    {
        log.log("Safety/State", state.name());
        log.log("Safety/SegmentS", lastElapsedS);
        log.log("Safety/DistanceM", lastDistanceM);
        log.log("Safety/PowerCap", limits.maxPower);
    }

    /** Normal end of a segment (motion finished, operator cancel handled by trip()). */
    public void endSegment(String outcome)
    {
        if (state == State.ACTIVE || state == State.ARMING)
        {
            state = State.IDLE;
            log.event("Safety", "fin segment " + segment + " : " + outcome);
        }
    }

    /** Forces a stop (also usable by the OpMode, e.g. sensor fault detected elsewhere). Latched. */
    public void trip(String code, String details)
    {
        if (limits.reportOnly)
        {
            // C1: warning only. Logged once per change of code so that a persistent condition does not flood the log.
            warningCount++;
            lastWarning = code + " : " + details;
            if (!code.equals(lastWarningCode))
            {
                lastWarningCode = code;
                log.log("Safety/Warning", lastWarning);
                log.event("Warning", "segment " + segment + " -> " + lastWarning + " (mode competition : pas d'arret)");
            }
            return;
        }
        if (state == State.TRIPPED) return;
        state = State.TRIPPED;
        reason = code + " : " + details;
        log.log("Safety/Reason", reason);
        log.event("EStop", "segment " + segment + " -> " + reason);
    }

    /** Power limited to [-maxPower, maxPower]. */
    public double clampPower(double p)
    {
        return Math.max(-limits.maxPower, Math.min(limits.maxPower, p));
    }

    public boolean isActive() { return state == State.ACTIVE; }
    public boolean isTripped() { return state == State.TRIPPED; }
    /** C1: number of conditions recorded in report-only mode (0 in normal mode). */
    public int getWarningCount() { return warningCount; }
    /** C1: last condition recorded in report-only mode ("" if none). */
    public String getLastWarning() { return lastWarning; }
    public State getState() { return state; }
    public String getReason() { return reason; }
    public double getElapsedS() { return lastElapsedS; }
    public Limits getLimits() { return limits; }
}
