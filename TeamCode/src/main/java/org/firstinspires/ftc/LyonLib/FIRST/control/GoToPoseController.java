/*******************************************************************************
 *
 * File        : GoToPoseController.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : "Go to pose" position controller for a holonomic base: overshoot-free braking
 *               profile, acceleration limits, shortest-path heading, ARRIVED / TIMEOUT states.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.control;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * Closed-loop controller that drives a holonomic (mecanum) base to a target pose and stops there precisely.
 *
 * <p>It is used for the final approach at the end of every followed path ({@code PathFollowRunner}) and for
 * standalone moves. It outputs a FIELD-frame velocity command; the caller converts it to robot frame
 * and to wheel powers (kinematics + feedforward).</p>
 *
 * <h2>Translation law (field frame)</h2>
 * Position error e = target - pose, distance d = |e|. The commanded speed is directed along e and has magnitude:
 * <pre>
 *   v = min( vMax , sqrt(2 * aDec * max(d - tolPos/2, 0)) , kP * d + I )
 *   v = max( v , min(vFriction, vProfile) )   while d is outside the tolerance (static friction floor)
 *   v = 0                                      once d &lt;= tolPos
 * </pre>
 * <ul>
 *   <li><b>Why the square-root term (braking profile)?</b> A body decelerating at constant aDec from speed v
 *       needs a distance v^2 / (2 aDec) to stop. Inverting it, sqrt(2 aDec d) is the highest speed from which
 *       the robot can still stop exactly at the target. Capping v with it gives a trapezoidal-like approach
 *       with NO OVERSHOOT by construction, as long as the real deceleration capability is at least aDec.
 *       aDec = aDecFraction * aMax (80 % by default) keeps a margin for that. The "- tolPos/2" shift makes
 *       the profile reach zero slightly before the target, inside the tolerance band.</li>
 *   <li><b>Why a proportional term as well?</b> Near the target the square root has an infinite slope
 *       (d(sqrt d)/dd -> infinity), which would make the loop chatter around the target. kP * d takes over
 *       in the last centimetres and gives a smooth, linear convergence.</li>
 *   <li><b>Why a friction floor?</b> Motors have a dead band (static friction, kS of the feedforward). Below
 *       about 12 mm, kP * d asks for a speed too small to move the robot, so it would stop 5-12 mm short and
 *       time out (found by the end-to-end simulation, F3). The floor keeps a minimum speed vFriction until
 *       the tolerance is reached, but never above the braking profile, so it cannot cause an overshoot.</li>
 *   <li><b>Integral term</b> (kI, disabled by default): only active within integralZone of the target and
 *       clamped to integralMax, to remove a small steady-state error without wind-up during the approach.</li>
 *   <li><b>Acceleration limit:</b> the change of the commanded velocity VECTOR is bounded to aMax * dt per
 *       loop (both speeding up and slowing down). Limiting the vector, not each axis, keeps the direction of
 *       the change, so the robot does not curve while accelerating.</li>
 * </ul>
 *
 * <h2>Heading law</h2>
 * Heading error wrapped to [-pi, pi] (shortest rotation), omega = kPh * e + kDh * de/dt, bounded by omegaMax and
 * by the same braking profile sqrt(2 * aDecFraction * alphaMax * |e|), with a rotational friction floor
 * omegaFriction outside the tolerance, and a change bounded to alphaMax * dt per loop.
 *
 * <h2>States</h2>
 * IDLE -&gt; RUNNING -&gt; ARRIVED (both tolerances held during settleTime; command becomes zero) or TIMEOUT
 * (command zero) when the elapsed time exceeds timeout + 1.5 * (distance / vMax + |rotation| / omegaMax).
 * That limit is evaluated once, on the first loop after {@link #start}, so that a long move is not aborted
 * halfway while a short move still fails fast. A new target restarts RUNNING.
 *
 * <p>Pure Java, no allocation except the returned {@link Command}; unit-tested on PC (GoToPoseSimTest,
 * PathFollowRunnerTest).</p>
 */
public final class GoToPoseController
{
    /** Controller state; see the class documentation. */
    public enum Status { IDLE, RUNNING, ARRIVED, TIMEOUT }

    /** Tuning parameters (SI units). Loaded from robot.properties (goto.* keys) by the teamcode. */
    public static final class Settings
    {
        public double vMax = 0.5, aMax = 1.5, aDecFraction = 0.8;      // m/s, m/s^2, fraction of aMax used by the braking profile
        public double omegaMax = 1.5, alphaMax = 6.0;                   // rad/s, rad/s^2
        public double kP = 1.15, kI = 0.0, kD = 0.0;                    // translation gains (1/s, 1/s^2, -)
        public double kPh = 3.0, kDh = 0.0;                             // heading gains (1/s, -)
        public double frictionDistance = 0.012, vFriction = 0.064;      // m (legacy threshold), m/s (static-friction speed floor)
        public double omegaFriction = 0.17;                             // rad/s: rotational floor outside tolerance (static friction)
        public double tolPos = 0.005, tolHeading = Math.toRadians(1.0); // m, rad
        public double settleTime = 0.3, timeout = 4.0;                  // s: time inside tolerance before ARRIVED; base timeout
        public double integralZone = 0.03, integralMax = 0.05;          // m, m/s: integral active only close to the target, clamped
    }

    /** Computed velocity command, FIELD frame (m/s, m/s, rad/s CCW positive). */
    public static final class Command
    {
        public double vx, vy, omega;
    }

    private final Settings s;
    private Status status = Status.IDLE;
    private Pose2d target = new Pose2d();
    private double startS, lastS = Double.NaN, settleStartS = Double.NaN;
    private double cmdVx, cmdVy, cmdOmega, integral, lastHeadingErr = Double.NaN;
    private double distance, headingErr, timeoutEffective = Double.NaN;

    /** @param settings tuning parameters; the object is kept by reference (live tuning possible). */
    public GoToPoseController(Settings settings)
    {
        this.s = settings;
    }

    /**
     * Sets a new target (field frame) and enters RUNNING. The internal command is NOT reset: it continues
     * from the current commanded velocity, so chaining a path into a go-to-pose has no velocity step.
     */
    public void start(Pose2d target, double nowS)
    {
        this.target = target.copy();
        status = Status.RUNNING;
        startS = nowS;
        lastS = Double.NaN;
        settleStartS = Double.NaN;
        integral = 0;
        lastHeadingErr = Double.NaN;
        timeoutEffective = Double.NaN;
    }

    /** Back to IDLE with a zero command. */
    public void stop()
    {
        status = Status.IDLE;
        cmdVx = cmdVy = cmdOmega = 0;
    }

    /**
     * Computes one control step. Call once per loop.
     *
     * @param pose current robot pose estimate (field frame)
     * @param nowS current time in seconds (monotonic)
     * @return field-frame velocity command; zero when not RUNNING
     */
    public Command update(Pose2d pose, double nowS)
    {
        Command c = new Command();
        double dt = Double.isNaN(lastS) ? 0.0 : Math.max(0.0, Math.min(0.1, nowS - lastS)); // dt clamped to [0, 0.1] s: one slow loop must not make the command jump
        lastS = nowS;

        double ex = target.xMeters - pose.xMeters, ey = target.yMeters - pose.yMeters;
        distance = Math.hypot(ex, ey);
        // IEEEremainder(x, 2pi) wraps to [-pi, pi]: always the shortest rotation
        headingErr = Math.IEEEremainder(target.headingRadians - pose.headingRadians, 2 * Math.PI);

        if (status != Status.RUNNING)
        {
            cmdVx = cmdVy = cmdOmega = 0;
            return c;
        }
        if (Double.isNaN(timeoutEffective))
            timeoutEffective = s.timeout + 1.5 * (distance / s.vMax + Math.abs(headingErr) / s.omegaMax);
        if (nowS - startS > timeoutEffective)
        {
            status = Status.TIMEOUT;
            cmdVx = cmdVy = cmdOmega = 0;
            return c;
        }
        // settle logic: tolerances must hold continuously for settleTime before ARRIVED
        boolean inTol = distance <= s.tolPos && Math.abs(headingErr) <= s.tolHeading;
        if (inTol)
        {
            if (Double.isNaN(settleStartS)) settleStartS = nowS;
            if (nowS - settleStartS >= s.settleTime)
            {
                status = Status.ARRIVED;
                cmdVx = cmdVy = cmdOmega = 0;
                return c;
            }
        }
        else
        {
            settleStartS = Double.NaN;
        }

        // ---- translation ----
        if (distance < s.integralZone) integral = clamp(integral + s.kI * distance * dt, s.integralMax);
        else integral = 0;
        double aDec = s.aDecFraction * s.aMax;
        double vProfile = Math.sqrt(2 * aDec * Math.max(distance - s.tolPos / 2, 0));
        double v = Math.min(s.vMax, Math.min(vProfile, s.kP * distance + integral));
        // F3: the friction floor applies down to the TOLERANCE (not only beyond frictionDistance = 12 mm).
        // Between 5 and 12 mm, kP * d could not overcome the motor dead band -> robot stuck, then TIMEOUT
        // (found by the end-to-end simulation, PathFollowRunnerTest). min(vFriction, vProfile): never faster
        // than the braking profile, so the floor cannot create an overshoot.
        if (distance > Math.min(s.frictionDistance, s.tolPos)) v = Math.min(s.vMax, Math.max(v, Math.min(s.vFriction, vProfile)));
        if (distance <= s.tolPos) v = 0; // inside tolerance: stop pushing in translation
        // desired velocity vector = v along the unit error vector e/d
        double wantVx = distance > 1e-9 ? v * ex / distance : 0, wantVy = distance > 1e-9 ? v * ey / distance : 0;
        // vector acceleration limit: |delta v| <= aMax * dt (direction of the change preserved)
        double dvx = wantVx - cmdVx, dvy = wantVy - cmdVy, dv = Math.hypot(dvx, dvy), maxDv = s.aMax * dt;
        if (dv > maxDv && dv > 0) { dvx *= maxDv / dv; dvy *= maxDv / dv; }
        cmdVx += dvx;
        cmdVy += dvy;

        // ---- heading ----
        double dErr = (Double.isNaN(lastHeadingErr) || dt <= 0) ? 0 : (headingErr - lastHeadingErr) / dt;
        lastHeadingErr = headingErr;
        double omegaProfile = Math.sqrt(2 * s.aDecFraction * s.alphaMax * Math.max(Math.abs(headingErr) - s.tolHeading / 2, 0));
        double wantOmega = clamp(s.kPh * headingErr + s.kDh * dErr, Math.min(s.omegaMax, omegaProfile));
        // rotational static-friction floor (otherwise the robot stalls just outside tolerance: seen in simulation)
        if (Math.abs(headingErr) > s.tolHeading && Math.abs(wantOmega) < s.omegaFriction)
            wantOmega = Math.signum(headingErr) * Math.min(s.omegaFriction, Math.max(omegaProfile, s.omegaFriction));
        if (Math.abs(headingErr) <= s.tolHeading) wantOmega = 0;
        double dOm = clamp(wantOmega - cmdOmega, s.alphaMax * dt);
        cmdOmega += dOm;

        c.vx = cmdVx;
        c.vy = cmdVy;
        c.omega = cmdOmega;
        return c;
    }

    /** Symmetric saturation to [-lim, lim]. */
    private static double clamp(double x, double lim)
    {
        return Math.max(-lim, Math.min(lim, x));
    }

    // ---- read-only accessors (telemetry, logging, tests) ----
    public Status getStatus() { return status; }
    public boolean isArrived() { return status == Status.ARRIVED; }
    public double getDistance() { return distance; }
    public double getHeadingError() { return headingErr; }
    public double getElapsed(double nowS) { return status == Status.IDLE ? 0 : nowS - startS; }
    public Pose2d getTarget() { return target.copy(); }
    /** Time limit actually used for this move (s), NaN before the first update. */
    public double getTimeoutEffective() { return timeoutEffective; }
}
