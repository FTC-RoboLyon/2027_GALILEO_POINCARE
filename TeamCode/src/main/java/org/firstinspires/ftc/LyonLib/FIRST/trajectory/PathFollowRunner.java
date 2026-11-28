/*******************************************************************************
 *
 * File        : PathFollowRunner.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : ALL the logic of one trajectory run (pre-start checks, FOLLOW -> GO_TO_POSE -> DONE
 *               phases, safety, power capping) outside the OpMode, so that it is tested on PC exactly
 *               as it runs on the robot.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.control.GoToPoseController;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.safety.SafetyMonitor;

import java.util.Locale;

/**
 * Runs one trajectory from start to precise stop. The OpMode only reads sensors, calls {@link #step} and writes
 * the returned powers to the motors.
 *
 * <h2>Why a separate runner?</h2>
 * The same object runs in the robot OpModes, in the dry-run mode (SimMecanumPlant instead of motors) and in the
 * PC tests (PathFollowRunnerTest). Every bug found in simulation (e.g. the F3 friction stall) is therefore fixed in
 * the code that really drives the robot.
 *
 * <h2>Phases</h2>
 * READY --start()--&gt; FOLLOW (time-based tracking with MecanumTrajectoryFollower) --end of trajectory time--&gt;
 * GOTO (GoToPoseController on the end pose, removes the residual tracking error) --ARRIVED/TIMEOUT--&gt; DONE.
 * Any safety trip, or a tracking error above maxPositionError / maxHeadingError, goes to STOPPED (zero power).
 *
 * <h2>Time scaling (alpha = follow.timeScale)</h2>
 * Running the trajectory at a fraction alpha of its speed means sampling it at time alpha*t. By the chain rule the
 * reference velocities are multiplied by alpha and the accelerations by alpha^2. This lets the team rehearse a path
 * slowly (0.3, 0.5) without re-exporting it from PathPlanner.
 *
 * <h2>Feasibility checks before moving (F4/F5)</h2>
 * {@link #requiredPower} replays the whole trajectory through the feedforward model only, and returns the highest
 * wheel power it will need at a given battery voltage. The path is refused if that exceeds
 * (powerCap - powerMargin): the margin is kept for the feedback correction, otherwise the controller would saturate
 * and the robot would leave the path. The check uses the battery voltage UNDER LOAD (planningBattery = 11.5 V;
 * measured drop 12.8 -&gt; 11.3 V while driving), not the resting voltage, which is optimistic.
 * {@link #maxFeasibleWheelSpeed} inverts the same model: ((cap - margin) * V / Vnom - kS) / kV is the wheel speed to
 * enter as maxDriveSpeed in PathPlanner.
 *
 * <h2>Output capping</h2>
 * The four powers are scaled by a common factor if one exceeds powerCap (direction preserved); each saturation is
 * counted (Follow/Saturations) because it means the robot could not follow the model.
 */
public final class PathFollowRunner
{
    /** Run phase (see class documentation). */
    public enum Phase { READY, FOLLOW, GOTO, DONE, STOPPED }

    /** Tuning (follow.*, safety.* keys). */
    public static final class Settings
    {
        public double alpha = 0.3;                    // time scale (follow.timeScale): 1 = PathPlanner speed
        public double maxPositionError = 0.10;        // m: tracking error that stops the run
        public double maxHeadingError = Math.toRadians(10); // rad: same, heading
        public double powerCap = 0.30;                // safety.testMaxPower
        public double batteryMin = 12.0;              // V: minimum battery to start
        public double startTolPos = 0.005, startTolHeading = Math.toRadians(0.5); // required accuracy of the start pose
        public double powerMargin = 0.10;             // power reserved for the feedback correction
        public double planningBattery = 11.5;         // F4: battery voltage UNDER LOAD used for feasibility (measured drop 12.8 -> 11.3 V)
        public double gotoExtraS = 10.0;              // s: extra time allowed for GO_TO_POSE in the safety segment
        public double accelFilterS = 0.10;            // F7: smoothing window of the path accelerations (s)
        public double maxAccel = 4.0;                 // F7: clipping (m/s^2), physically < ~8 for a mecanum base
        public double maxAlpha = 20.0;                // F7: angular clipping (rad/s^2)
    }

    private final FtcTrajectory traj;
    private final MecanumTrajectoryFollower follower;
    private final GoToPoseController gotoCtrl;
    private final SafetyMonitor safety;
    private final Settings s;
    private final RealtimeLogger log;
    private final FtcTrajectory.Sample ref = new FtcTrajectory.Sample();
    private final Pose2d startPose, endPose;

    private Phase phase = Phase.READY;
    private String msg = "pret";
    private double tStart = Double.NaN, maxErrPos, maxErrHeading, maxCross, tBegin = Double.NaN, tEnd = Double.NaN;
    private int saturations;
    private double[] lastPower = new double[4];

    /** Builds the runner and conditions the trajectory accelerations once (F7), before any check is computed. */
    public PathFollowRunner(FtcTrajectory traj, MecanumTrajectoryFollower follower, GoToPoseController gotoCtrl,
                            SafetyMonitor safety, Settings s, RealtimeLogger log)
    {
        this.traj = traj; this.follower = follower; this.gotoCtrl = gotoCtrl; this.safety = safety; this.s = s; this.log = log;
        traj.conditionAccelerations(s.accelFilterS, s.maxAccel, s.maxAlpha); // F7: before any computation
        log.event("Follow", traj.getConditioningInfo());
        double[] a = traj.getStartPose(), b = traj.getEndPose();
        startPose = new Pose2d(a[0], a[1], a[2]);
        endPose = new Pose2d(b[0], b[1], b[2]);
    }

    /**
     * Highest wheel power the feedforward alone (no correction) will request over the whole path at this battery
     * voltage, with the time scale applied (velocities * alpha, accelerations * alpha^2).
     */
    public double requiredPower(double battery)
    {
        MecanumTrajectoryFollower.Settings f = follower.getSettings();
        FtcTrajectory.Sample r = new FtcTrajectory.Sample();
        double max = 0, comp = battery > 1 ? f.nominalVoltage / battery : 1;
        for (double t = 0; t <= traj.getTotalTime(); t += traj.getDt())
        {
            traj.sample(t, r);
            double c = Math.cos(r.theta), sn = Math.sin(r.theta);
            // P2: same lateral gain as the follower, so the power check sees what will really be sent to the motors
            double vx = s.alpha * (c * r.vx + sn * r.vy), vy = s.alpha * (-sn * r.vx + c * r.vy) * f.strafeGain, wl = s.alpha * r.omega * f.lever;
            double ax = s.alpha * s.alpha * (c * r.ax + sn * r.ay), ay = s.alpha * s.alpha * (-sn * r.ax + c * r.ay) * f.strafeGain, al = s.alpha * s.alpha * r.alpha * f.lever;
            double[] v = {vx - vy - wl, vx + vy + wl, vx + vy - wl, vx - vy + wl}, ac = {ax - ay - al, ax + ay + al, ax + ay - al, ax - ay + al};
            for (int i = 0; i < 4; i++)
                if (Math.abs(v[i]) > 1e-4 || Math.abs(ac[i]) > 1e-4)
                    max = Math.max(max, Math.abs(f.kS * Math.signum(v[i]) + f.kV * v[i] + f.kA * ac[i]) * comp);
        }
        return max;
    }

    /**
     * F4: highest achievable WHEEL speed with the allowed power minus the correction margin, at the planning voltage:
     * ((cap - margin) * V / Vnom - kS) / kV (feedforward model solved for v with a = 0). This is the value to enter in
     * PathPlanner as maxDriveSpeed (robot 5553: about 1.38 m/s at cap 1.0).
     */
    public double maxFeasibleWheelSpeed()
    {
        MecanumTrajectoryFollower.Settings f = follower.getSettings();
        double u = (Math.min(1.0, s.powerCap) - s.powerMargin) * s.planningBattery / f.nominalVoltage;
        return Math.max(0.0, (u - f.kS) / f.kV);
    }

    /** F4: highest wheel speed requested by the path, at time scale alpha. */
    public double pathPeakWheelSpeed()
    {
        return traj.maxWheelSpeedOf(follower.getSettings().lever) * s.alpha;
    }

    /** Pre-start checks (sensor, battery, start pose within tolerance, power). @return null if start allowed, else the reason (shown to the operator). */
    public String precheck(Pose2d pose, double battery, boolean sensorOk)
    {
        if (!sensorOk) return "capteur de localisation pas pret";
        if (battery > 0 && battery < s.batteryMin) return String.format(Locale.ROOT, "batterie %.2f V < %.2f V", battery, s.batteryMin);
        double dp = Math.hypot(pose.xMeters - startPose.xMeters, pose.yMeters - startPose.yMeters);
        double dh = Math.abs(FtcTrajectory.angleDiff(pose.headingRadians, startPose.headingRadians));
        if (dp > s.startTolPos || dh > s.startTolHeading)
            return String.format(Locale.ROOT, "pose %.1f mm / %.2f deg loin de start_pose : replacer au gabarit et refaire CARRE", dp * 1000, Math.toDegrees(dh));
        return powerCheck(battery);
    }

    /** F5: power check only (used for each path of a sequence); null if feasible. */
    public String powerCheck(double battery)
    {
        // F4: feasibility judged at the voltage UNDER LOAD (the lower of the two), not at rest
        double need = requiredPower(Math.min(battery, s.planningBattery));
        if (need > Math.min(1.0, s.powerCap) - s.powerMargin)
            return String.format(Locale.ROOT, "le chemin demande %.2f de puissance a %.1f V pour %.2f autorise moins %.2f de marge : roue max realisable %.2f m/s, le chemin en demande %.2f -> "
                    + "regler maxDriveSpeed <= %.2f dans PathPlanner et reexporter, ou baisser follow.timeScale, ou relever safety.testMaxPower",
                    need, Math.min(battery, s.planningBattery), s.powerCap, s.powerMargin, maxFeasibleWheelSpeed(), pathPeakWheelSpeed(), maxFeasibleWheelSpeed());
        return null;
    }

    /** Starts the run: opens a safety segment long enough for the scaled path + GO_TO_POSE. */
    public void start(double now, Pose2d pose)
    {
        safety.startSegment("suivi", traj.getTotalTime() / s.alpha + 3.0 + s.gotoExtraS, now, pose.xMeters, pose.yMeters);
        tBegin = now;
        phase = Phase.FOLLOW;
        msg = "suivi en cours";
        log.event("Follow", String.format(Locale.ROOT, "depart : alpha %.2f, duree %.2f s, puissance requise %.2f / %.2f",
                s.alpha, traj.getTotalTime() / s.alpha, requiredPower(12.0), s.powerCap));
    }

    /**
     * One loop.
     *
     * @param now      time (s)
     * @param pose     fused pose estimate
     * @param battery  battery voltage (V)
     * @param anyInput true if the operator touched the gamepad (safety abort)
     * @param sensorOk localization sensor ready
     * @param loopMs   duration of the previous loop (ms), for the loop-overrun trip
     * @return powers FL, FR, RL, RR, already capped
     */
    public double[] step(double now, Pose2d pose, double battery, boolean anyInput, boolean sensorOk, double loopMs)
    {
        double[] p = new double[4];
        if (phase == Phase.FOLLOW || phase == Phase.GOTO)
        {
            safety.update(now, anyInput, true, pose.xMeters, pose.yMeters, sensorOk, loopMs, battery);
            if (safety.isActive())
            {
                if (phase == Phase.FOLLOW)
                {
                    if (Double.isNaN(tStart)) tStart = now;
                    double t = now - tStart, a = s.alpha;
                    traj.sample(a * t, ref);
                    // time scaling: d/dt of r(a t) = a r'(a t), second derivative = a^2 r''(a t)
                    ref.vx *= a; ref.vy *= a; ref.omega *= a; ref.ax *= a * a; ref.ay *= a * a; ref.alpha *= a * a;
                    p = follower.update(ref, pose.xMeters, pose.yMeters, pose.headingRadians, battery);
                    maxErrPos = Math.max(maxErrPos, follower.getLastPositionError());
                    maxErrHeading = Math.max(maxErrHeading, Math.abs(follower.getLastHeadingError()));
                    double sp = Math.hypot(ref.vx, ref.vy);
                    if (sp > 0.05) // F5: CROSS-TRACK error = |v x e| / |v| (distance from the path line, criterion P2: <= 3 cm)
                        maxCross = Math.max(maxCross, Math.abs((ref.vx * (ref.y - pose.yMeters) - ref.vy * (ref.x - pose.xMeters)) / sp));
                    if (follower.getLastPositionError() > s.maxPositionError)
                        safety.trip("SUIVI", String.format(Locale.ROOT, "ecart de position %.0f mm > %.0f mm", follower.getLastPositionError() * 1000, s.maxPositionError * 1000));
                    else if (Math.abs(follower.getLastHeadingError()) > s.maxHeadingError)
                        safety.trip("SUIVI", String.format(Locale.ROOT, "ecart de cap %.1f deg > %.1f deg", Math.toDegrees(follower.getLastHeadingError()), Math.toDegrees(s.maxHeadingError)));
                    // C1: end-of-trajectory test no longer in the else-chain: in report-only mode a large tracking error
                    // is only a warning, and the run must still go on to GO_TO_POSE when the trajectory time is over.
                    if (!safety.isTripped() && a * t >= traj.getTotalTime())
                    {
                        phase = Phase.GOTO;
                        gotoCtrl.start(endPose, now);
                        log.event("Follow", String.format(Locale.ROOT, "fin du temps : ecart %.1f mm -> GO_TO_POSE", follower.getLastPositionError() * 1000));
                    }
                }
                else
                {
                    GoToPoseController.Command c = gotoCtrl.update(pose, now);
                    p = follower.fieldToPowers(c.vx, c.vy, c.omega, 0, 0, 0, pose.headingRadians, battery);
                    GoToPoseController.Status st = gotoCtrl.getStatus();
                    if (st == GoToPoseController.Status.ARRIVED || st == GoToPoseController.Status.TIMEOUT)
                    {
                        phase = Phase.DONE;
                        tEnd = now;
                        safety.endSegment(st.name());
                        msg = String.format(Locale.ROOT, "%s : ecart final estime %.1f mm, %.2f deg | ecart max en suivi %.0f mm, %.1f deg",
                                st == GoToPoseController.Status.ARRIVED ? "ARRIVE" : "EXPIRATION",
                                gotoCtrl.getDistance() * 1000, Math.toDegrees(gotoCtrl.getHeadingError()), maxErrPos * 1000, Math.toDegrees(maxErrHeading));
                        log.event("Follow", msg);
                        p = new double[4];
                    }
                }
            }
            else if (!safety.isTripped()) p = new double[4]; // ARMING: wait for the operator to release the buttons
            if (safety.isTripped())
            {
                phase = Phase.STOPPED;
                msg = "ARRET : " + safety.getReason();
                p = new double[4];
            }
        }
        else safety.logState();
        // common capping (direction preserved)
        double max = 0;
        for (double q : p) max = Math.max(max, Math.abs(q));
        double cap = Math.min(1.0, s.powerCap);
        if (max > cap) { saturations++; for (int i = 0; i < 4; i++) p[i] *= cap / max; }
        lastPower = p.clone();
        log.log("Follow/Phase", phase.name());
        log.log("Follow/PosErrorM", follower.getLastPositionError());
        log.log("Follow/HeadingErrorDeg", Math.toDegrees(follower.getLastHeadingError()));
        log.logPose("Follow/Ref", new Pose2d(ref.x, ref.y, ref.theta));
        log.log("Follow/Power", p);
        log.log("Follow/WheelCmdMps", follower.getWheelCommands());
        log.logInt("Follow/Saturations", saturations);
        return p;
    }

    public Phase getPhase() { return phase; }
    public String getMessage() { return msg; }
    public double getMaxPositionError() { return maxErrPos; }
    public double getMaxHeadingError() { return maxErrHeading; }
    public double getMaxCrossTrack() { return maxCross; }
    public double getDuration() { return Double.isNaN(tEnd) || Double.isNaN(tBegin) ? Double.NaN : tEnd - tBegin; }
    public boolean isArrived() { return phase == Phase.DONE && gotoCtrl.getStatus() == GoToPoseController.Status.ARRIVED; }
    public FtcTrajectory getTrajectory() { return traj; }
    public int getSaturations() { return saturations; }
    public Pose2d getStartPose() { return startPose.copy(); }
    public Pose2d getEndPose() { return endPose.copy(); }
    public double[] getLastPower() { return lastPower.clone(); }
    public GoToPoseController getGoTo() { return gotoCtrl; }
}
