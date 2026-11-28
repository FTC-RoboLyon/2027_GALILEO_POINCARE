/*******************************************************************************
 *
 * File        : MecanumTrajectoryFollower.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Sampled-trajectory follower: proportional pose correction (field frame) + per-wheel
 *               feedforward (kS, kV, kA) with battery-voltage compensation.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

/**
 * Converts a trajectory reference sample and the measured pose into the four mecanum wheel powers.
 *
 * <h2>Control law (spec 22/10, step 4)</h2>
 * <pre>
 *   vx = vx_ref + kPxy (x_ref - x)          vy = vy_ref + kPxy (y_ref - y)          (field frame)
 *   omega = omega_ref + kPtheta * wrap(theta_ref - theta)
 *   -&gt; rotate to robot frame with the MEASURED heading -&gt; mecanum wheel speeds (FL, FR, RL, RR)
 *   -&gt; common desaturation to the PHYSICAL wheel speed limit
 *   -&gt; power = (kS sgn(v) + kV v + kA a) * (Vnominal / Vbattery), clamped to [-1, 1]
 * </pre>
 *
 * <h2>Design choices</h2>
 * <ul>
 *   <li><b>Feedforward does the work, feedback corrects.</b> With a good kS/kV/kA model (Cal05), the reference
 *       velocity/acceleration alone drives the robot along the path; the proportional term only removes the
 *       residual drift. That keeps kPxy low (no oscillation) and makes tracking independent of loop jitter.</li>
 *   <li><b>No per-wheel velocity loop</b> (decision F1): the robot's position is closed through the Pinpoint pose,
 *       which already includes wheel slip; a wheel-speed PID would fight slip instead of correcting position.</li>
 *   <li><b>Measured heading for the rotation</b>: the field-to-robot rotation uses the actual heading, so a heading
 *       error does not turn into a translation error.</li>
 *   <li><b>Common desaturation</b>: if a wheel would exceed maxWheelSpeed, ALL four speeds are scaled by the same
 *       factor, which preserves the direction of motion (the robot slows down instead of curving).</li>
 *   <li><b>Voltage compensation</b>: the model is identified at nominalVoltage (12 V); multiplying by
 *       Vnominal / Vbattery gives the same wheel speed whatever the battery state.</li>
 * </ul>
 * LyonLib units: kS in duty (power fraction), kV in duty.s/m, kA in duty.s^2/m, at the nominal voltage
 * (ff.nominalVoltage). Kinematics identical to MecanumKinematics (symmetric base, lever = track/2 + wheelbase/2).
 */
public final class MecanumTrajectoryFollower
{
    /** Tuning (follow.* and ff.* keys). */
    public static final class Settings
    {
        public double kPxy = 3.0, kPtheta = 3.0;   // 1/s
        public double maxWheelSpeed = 1.6;          // m/s, PHYSICAL limit (not the planning speed)
        // feedforward model, identified by Cal05 (robot 5553: kS 0.065, kV 0.577, kA 0.075)
        public double kS = 0.0, kV = 0.785, kA = 0.0, nominalVoltage = 12.0;
        public double lever = 0.375;                // m = track/2 + wheelbase/2
        /**
         * P2 (27/11): gain applied to the ROBOT-FRAME lateral velocity and acceleration before the inverse kinematics.
         * Field logs of 21/11: while strafing, the robot only achieves ~0.69 of the commanded lateral speed (wheels
         * reach ~0.78 of their command because the rollers load the motors more than in the forward ramp of Cal05,
         * and the robot then slips ~11 % on its rollers), against ~0.92 forward. Result: 40-53 mm lateral lag and
         * GO_TO_POSE stalled 16-24 mm short of the target (TIMEOUT). strafeGain = 1 / lateral efficiency compensates
         * it in the feedforward; 1.0 = previous behaviour.
         */
        public double strafeGain = 1.0;
    }

    private final Settings s;
    private final double[] wheelCmd = new double[4], power = new double[4];
    private double lastErrPos, lastErrHeading;

    public MecanumTrajectoryFollower(Settings s)
    {
        this.s = s;
    }

    /**
     * One tracking step.
     *
     * @param ref     reference sample at the current trajectory time
     * @param x       measured x (field, m)
     * @param y       measured y (field, m)
     * @param theta   measured heading (rad)
     * @param battery battery voltage (V); values &lt;= 1 V disable the compensation
     * @return powers FL, FR, RL, RR in [-1, 1] (new array)
     */
    public double[] update(FtcTrajectory.Sample ref, double x, double y, double theta, double battery)
    {
        lastErrPos = Math.hypot(ref.x - x, ref.y - y);
        lastErrHeading = FtcTrajectory.angleDiff(ref.theta, theta);
        double vxF = ref.vx + s.kPxy * (ref.x - x);
        double vyF = ref.vy + s.kPxy * (ref.y - y);
        double w = ref.omega + s.kPtheta * lastErrHeading;
        return fieldToPowers(vxF, vyF, w, ref.ax, ref.ay, ref.alpha, theta, battery);
    }

    /**
     * FIELD velocities / accelerations -&gt; wheel powers, using the measured heading. Also used by the GO_TO_POSE
     * phase (with zero acceleration), so both phases share exactly the same actuator model.
     */
    public double[] fieldToPowers(double vxF, double vyF, double w, double axF, double ayF, double alpha, double theta, double battery)
    {
        // field -> robot frame: rotation by -theta
        double c = Math.cos(theta), sn = Math.sin(theta);
        // P2: lateral (robot y) components multiplied by strafeGain (strafing efficiency, see Settings.strafeGain)
        double vx = c * vxF + sn * vyF, vy = (-sn * vxF + c * vyF) * s.strafeGain;
        double ax = c * axF + sn * ayF, ay = (-sn * axF + c * ayF) * s.strafeGain;
        double[] v = wheels(vx, vy, w * s.lever);
        double[] a = wheels(ax, ay, alpha * s.lever);
        double max = 0;
        for (double q : v) max = Math.max(max, Math.abs(q));
        double k = max > s.maxWheelSpeed ? s.maxWheelSpeed / max : 1.0; // same factor for all wheels: direction preserved
        double comp = battery > 1.0 ? s.nominalVoltage / battery : 1.0;
        for (int i = 0; i < 4; i++)
        {
            double vi = v[i] * k;
            wheelCmd[i] = vi;
            // kS only when the wheel must move (avoids chattering around zero speed)
            double u = (Math.abs(vi) > 1e-4 ? s.kS * Math.signum(vi) : 0.0) + s.kV * vi + s.kA * a[i];
            power[i] = Math.max(-1, Math.min(1, u * comp));
        }
        return power.clone();
    }

    /** Inverse mecanum kinematics, FL, FR, RL, RR (same signs as MecanumKinematics.toWheelSpeeds); wl = omega * lever. */
    static double[] wheels(double vx, double vy, double wl)
    {
        return new double[] {vx - vy - wl, vx + vy + wl, vx + vy - wl, vx - vy + wl};
    }

    public double[] getWheelCommands() { return wheelCmd.clone(); }
    public double getLastPositionError() { return lastErrPos; }
    public double getLastHeadingError() { return lastErrHeading; }
    public Settings getSettings() { return s; }
}
