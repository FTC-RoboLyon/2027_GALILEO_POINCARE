/*******************************************************************************
 *
 * File        : DeadWheelLocalizer.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Incremental localization: dead wheels (goBILDA Pinpoint) as the PRIMARY sensor, OTOS as
 *               an independent MONITOR and, when measurements justify it, a weighted fusion partner.
 *               Default estimator of the robot (fusion.estimator = DEADWHEEL).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.localization;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

/**
 * Default robot localizer: integrates the dead-wheel increments of the Pinpoint and uses the optical
 * sensor (SparkFun OTOS) as a watchdog.
 *
 * <h2>Why this localizer (decision A7, 20/10)</h2>
 * Measurements on the robot: the Pinpoint heading is accurate to about 0.002 deg per turn; the OTOS heading drifts
 * 2 to 7 deg/min at rest and its linear scale changes by about 2 % from one run to the next; the drive motors had
 * no encoders at that time, so the wheel model of the EKF ({@link MecanumLocalizer}) predicted nothing useful.
 * A simpler, deterministic estimator was therefore chosen. The EKF is kept as an option (fusion.estimator = EKF).
 *
 * <h2>Algorithm (every loop)</h2>
 * <ul>
 *   <li><b>Heading</b> = Pinpoint IMU heading + headingOffset, wrapped to [-pi, pi]. headingOffset is set by
 *       {@link #ResetPos}/{@link #Init} so that the field heading equals the requested pose.</li>
 *   <li><b>Translation</b> = Pinpoint increment (dx, dy between two loops), rotated by headingOffset into the
 *       field frame. Integrating increments (instead of copying the Pinpoint absolute pose) is what makes a
 *       pose reset and a later fusion with another sensor possible without touching the sensor itself.</li>
 *   <li><b>Optional fusion</b> (only if an OTOS is present and fusion.otosWeight = w &gt; 0):
 *       increment = (1 - w) * Pinpoint increment + w * OTOS increment. The OTOS increment is first ROTATED
 *       into the Pinpoint frame using the difference of the two sensors' mid-step headings: this way the
 *       OTOS heading drift does not contaminate its translation. For two increment sensors with constant,
 *       independent noise, the optimal weight is w = sigma_P^2 / (sigma_P^2 + sigma_O^2) (this is the exact
 *       Kalman gain of that simple case). w = 0 by default: fusion is only enabled once a measurement campaign
 *       justifies it (see docs/ETUDE_OTOS.md), without recompiling.</li>
 *   <li><b>Monitoring</b> (always, as soon as an OTOS exists): both sensors' displacements are accumulated over
 *       a window of about 0.5 m (or 3 s). If |dP - dO| &gt; tolAbs + tolRel * pathLength the window is flagged as
 *       a FAULT (pod slipping or lifted, OTOS losing tracking). The relative term accounts for the OTOS scale
 *       error (1-5 % in the datasheet, about 2 % measured). Exposed by {@link #IsHealthy()} and logged.</li>
 * </ul>
 * No OTOS information is lost: its raw pose, the discrepancy and the threshold are logged for offline study
 * (pc_tools/otos_analyse.py). Entry point for future absolute corrections (AprilTags): {@link #ResetPos}.
 *
 * <p>Logging: this class is the SINGLE owner of Localization/Pinpoint/Pose, Localization/OTOS/Pose and
 * Localization/Fused/Pose (OpModes must not log them again).</p>
 */
public class DeadWheelLocalizer extends RobotLocalizer
{
    /** Tuning (read from robot.properties by RobotFactory: fusion.* keys). */
    public static final class Settings
    {
        public double otosWeight = 0.0;      // 0 = monitoring only, 1 = OTOS only
        public double windowDistanceM = 0.5;  // monitoring window length (path length, m)
        public double windowMaxS = 3.0;       // maximum window duration (s)
        public double tolAbsM = 0.02;         // absolute tolerance per window (m)
        public double tolRel = 0.10;          // relative tolerance (OTOS scale: 1-5 % datasheet, ~2 % measured)
    }

    private final LocalizationSensor primary;
    private final LocalizationSensor secondary; // may be null (no OTOS)
    private final Settings s;
    private final RealtimeLogger log;

    private Pose2d fused = new Pose2d();
    private Pose2d lastPrim = new Pose2d(), lastSec = new Pose2d();
    private double headingOffset = 0.0; // field heading - Pinpoint heading (rad)
    private boolean synced = false;

    // monitoring window accumulators (field frame, m)
    private double accPx, accPy, accSx, accSy, accPath, winStartS = Double.NaN;
    private boolean currentFault = false;
    private int faultCount = 0, windowCount = 0;
    private double lastDiscrepancyM = 0, lastThresholdM = 0;

    /**
     * @param primary   Pinpoint wrapper (mandatory)
     * @param secondary OTOS wrapper, or null
     * @param settings  fusion / monitoring tuning
     * @param logger    realtime logger (null allowed: NoOpLogger)
     */
    public DeadWheelLocalizer(LocalizationSensor primary, LocalizationSensor secondary, Settings settings, RealtimeLogger logger)
    {
        super(logger);
        this.primary = primary;
        this.secondary = secondary;
        this.s = settings;
        this.log = logger == null ? new org.firstinspires.ftc.LyonLib.FIRST.logging.common.NoOpLogger() : logger;
        AddSensor(primary);
        if (secondary != null) AddSensor(secondary);
    }

    @Override
    public void Init(Pose2d startingPos)
    {
        super.Init(startingPos);
        sync(startingPos);
    }

    @Override
    public void ResetPos(Pose2d pos)
    {
        super.ResetPos(pos); // also re-seeds the sensors themselves
        sync(pos);
    }

    /** Re-anchors the integration on {@code pose}: stores the sensors' current readings as reference. */
    private void sync(Pose2d pose)
    {
        fused = pose.copy();
        lastPrim = primary.GetLastEstimatedPos();
        lastSec = secondary == null ? new Pose2d() : secondary.GetLastEstimatedPos();
        headingOffset = wrap(pose.headingRadians - lastPrim.headingRadians);
        EstimatedPos = fused.copy();
        resetWindow(Double.NaN);
        synced = true;
    }

    @Override
    public Pose2d Update(double timestamp)
    {
        Pose2d p = primary.Update();
        Pose2d o = secondary == null ? null : secondary.Update();
        if (!synced) sync(p);

        // Pinpoint increment, expressed in the fused (field) frame by rotating it by headingOffset
        double[] f = rotate(p.xMeters - lastPrim.xMeters, p.yMeters - lastPrim.yMeters, headingOffset);
        double fx = f[0], fy = f[1];

        if (o != null)
        {
            // OTOS increment: OTOS frame -> Pinpoint frame (difference of the mid-step headings) -> fused frame.
            // Using the mid-step heading is the midpoint rule: second-order accurate while turning.
            double thP = mid(lastPrim.headingRadians, p.headingRadians), thO = mid(lastSec.headingRadians, o.headingRadians);
            double[] g = rotate(o.xMeters - lastSec.xMeters, o.yMeters - lastSec.yMeters, wrap(thP - thO) + headingOffset);
            monitor(timestamp, fx, fy, g[0], g[1]);
            double w = Math.max(0.0, Math.min(1.0, s.otosWeight));
            fx = (1 - w) * fx + w * g[0];
            fy = (1 - w) * fy + w * g[1];
            log.logPose("Localization/OTOS/Pose", o); // raw OTOS pose (its own heading): OTOS study, replay
        }

        fused = new Pose2d(fused.xMeters + fx, fused.yMeters + fy, wrap(p.headingRadians + headingOffset));
        lastPrim = p;
        if (o != null) lastSec = o;
        EstimatedPos = fused.copy();
        lastTimestamp = timestamp;
        // G2: the localizer is the ONLY owner of these signals (OpModes do not log them again)
        log.logPose("Localization/Pinpoint/Pose", p);
        log.logPose("Localization/Fused/Pose", fused);
        return fused.copy();
    }

    /** Accumulates both increments and judges the window when it is full (distance) or expired (time). */
    private void monitor(double t, double fx, double fy, double gx, double gy)
    {
        if (Double.isNaN(winStartS)) winStartS = t;
        accPx += fx; accPy += fy; accSx += gx; accSy += gy;
        accPath += Math.hypot(fx, fy);
        boolean full = accPath >= s.windowDistanceM;
        boolean timeout = t - winStartS >= s.windowMaxS;
        if (!full && !timeout) return;
        if (accPath >= 0.05) // only judge windows with a meaningful path (>= 5 cm)
        {
            lastDiscrepancyM = Math.hypot(accPx - accSx, accPy - accSy);
            lastThresholdM = s.tolAbsM + s.tolRel * accPath;
            boolean fault = lastDiscrepancyM > lastThresholdM;
            windowCount++;
            if (fault)
            {
                faultCount++;
                log.event("Localization", String.format(java.util.Locale.ROOT,
                        "DEFAUT surveillance : ecart Pinpoint/OTOS %.0f mm > seuil %.0f mm sur %.2f m", lastDiscrepancyM * 1000, lastThresholdM * 1000, accPath));
            }
            currentFault = fault;
            log.log("Localization/Monitor/DiscrepancyM", lastDiscrepancyM);
            log.log("Localization/Monitor/ThresholdM", lastThresholdM);
            log.log("Localization/Monitor/WindowPathM", accPath);
        }
        else
        {
            currentFault = false; // robot almost still: nothing to judge
        }
        log.log("Localization/Monitor/Fault", currentFault);
        log.logInt("Localization/Monitor/FaultCount", faultCount);
        resetWindow(t);
    }

    private void resetWindow(double t)
    {
        accPx = accPy = accSx = accSy = accPath = 0;
        winStartS = t;
    }

    @Override
    protected Pose2d CalculatePosWithModel(double timestamp)
    {
        return EstimatedPos.copy(); // unused: the dead-wheel increment IS the motion model
    }

    /** false if the last monitoring window detected an abnormal Pinpoint/OTOS discrepancy. */
    public boolean IsHealthy() { return !currentFault; }
    public int GetFaultCount() { return faultCount; }
    public int GetWindowCount() { return windowCount; }
    public double GetLastDiscrepancyM() { return lastDiscrepancyM; }
    public double GetLastThresholdM() { return lastThresholdM; }
    public boolean HasMonitor() { return secondary != null; }

    // ---- helpers ----
    /** Wraps an angle to [-pi, pi]. */
    static double wrap(double a) { return Math.IEEEremainder(a, 2 * Math.PI); }
    /** Mid-angle of a and b along the shortest arc (safe across the +/-pi boundary). */
    static double mid(double a, double b) { return a + wrap(b - a) / 2; }
    /** Rotates the vector (x, y) by ang radians (CCW). */
    static double[] rotate(double x, double y, double ang)
    {
        double c = Math.cos(ang), sn = Math.sin(ang);
        return new double[] {c * x - sn * y, sn * x + c * y};
    }
}
