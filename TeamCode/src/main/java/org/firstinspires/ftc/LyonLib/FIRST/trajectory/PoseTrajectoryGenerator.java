/*******************************************************************************
 *
 * File        : PoseTrajectoryGenerator.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : ON-THE-FLY trajectory to a target pose (GOTO step): straight line, synchronized trapezoidal
 *               velocity profiles for translation and rotation, sampled in the FtcTrajectory format so that
 *               EXACTLY the same follower as for PathPlanner paths is used.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

import java.io.IOException;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Generates a smooth trajectory from one pose to another, at runtime (sequence step "GOTO x y heading").
 *
 * <p>Scope (open decision no. 4 of the specification): smooth motion to a target pose, NO obstacle avoidance.
 * Translation follows the straight line start -&gt; target; the heading turns along the shortest arc during the same
 * time. Both trapezoidal profiles are stretched to the duration of the slower one, so the robot reaches the position
 * AND the heading at the same instant, with zero velocity. (A full time-optimal planner for curved paths,
 * ToppTrajectoryGenerator, is kept in the library for later.)</p>
 *
 * <h2>Trapezoidal profile math (distance d, cruise speed v, acceleration a)</h2>
 * <ul>
 *   <li>Accelerating to v and braking from v together cover v^2/a. If d &gt;= v^2/a the profile has a cruise phase and
 *       lasts T = d/v + v/a; otherwise it is a triangle that never reaches v: T = 2 sqrt(d/a) ({@link #minTime}).</li>
 *   <li>To stretch a profile to a LONGER duration T (synchronization), keep a and lower the cruise speed: the area
 *       of the trapezoid is d = v (T - v/a), i.e. v^2/a - vT + d = 0, whose smaller root is
 *       v = (aT - sqrt(a^2 T^2 - 4ad)) / 2 ({@link #cruiseFor}).</li>
 *   <li>The total duration is rounded UP to a whole number of steps dt so that the last row lands exactly on T and
 *       holds the exact target (no interpolation error at the end).</li>
 * </ul>
 *
 * <p>Frame: same as the PathPlanner FTC paths (field, origin at the centre, m, rad).</p>
 */
public final class PoseTrajectoryGenerator
{
    /** Limits of the generated trajectory (before the follow.timeScale slow-down). */
    public static final class Limits
    {
        public double maxSpeed = 1.0;              // m/s
        public double maxAccel = 1.5;              // m/s^2
        public double maxOmega = Math.toRadians(180); // rad/s
        public double maxAlpha = Math.toRadians(360); // rad/s^2
        public double dt = 0.02;                   // s, sampling step

        /** Independent copy. */
        public Limits copy()
        {
            Limits l = new Limits();
            l.maxSpeed = maxSpeed; l.maxAccel = maxAccel; l.maxOmega = maxOmega; l.maxAlpha = maxAlpha; l.dt = dt;
            return l;
        }

        /** Copy with speeds (not accelerations) multiplied by k. */
        public Limits scaled(double k)
        {
            Limits l = copy();
            l.maxSpeed *= k; l.maxOmega *= k;
            return l;
        }
    }

    /** Judges whether a trajectory is feasible (e.g. PathFollowRunner power check). */
    public interface Feasibility
    {
        /** @return null if feasible, otherwise the reason. */
        String check(FtcTrajectory traj);
    }

    private PoseTrajectoryGenerator() {}

    /** Minimum duration of a trapezoidal profile (distance d &gt;= 0, max speed v, acceleration a). */
    static double minTime(double d, double v, double a)
    {
        if (d <= 1e-9) return 0;
        if (v <= 0 || a <= 0) return Double.POSITIVE_INFINITY;
        double dAcc = v * v / a; // distance needed to accelerate to v and brake back to 0
        return d >= dAcc ? d / v + v / a : 2 * Math.sqrt(d / a);
    }

    /** Cruise speed of a trapezoid that covers d in EXACTLY T (T &gt;= minTime) with acceleration a (smaller root, see class doc). */
    static double cruiseFor(double d, double T, double a)
    {
        if (d <= 1e-9 || T <= 0) return 0;
        double disc = a * a * T * T - 4 * a * d;
        return (a * T - Math.sqrt(Math.max(0, disc))) / 2;
    }

    /** Position, velocity, acceleration at time t of a trapezoid (cruise v, acceleration a, duration T) into out[0..2]. */
    static void profile(double t, double v, double a, double T, double[] out)
    {
        if (v <= 0 || T <= 0) { out[0] = out[1] = out[2] = 0; return; }
        double ta = v / a, total = v * (T - ta);
        if (t <= 0) { out[0] = 0; out[1] = 0; out[2] = a; }
        else if (t < ta) { out[0] = 0.5 * a * t * t; out[1] = a * t; out[2] = a; }
        else if (t <= T - ta) { out[0] = 0.5 * a * ta * ta + v * (t - ta); out[1] = v; out[2] = 0; }
        else if (t < T) { double r = T - t; out[0] = total - 0.5 * a * r * r; out[1] = a * r; out[2] = -a; }
        else { out[0] = total; out[1] = 0; out[2] = 0; }
    }

    /** Trajectory from 'from' to 'to' with the given limits. @throws IOException if a limit is not &gt; 0. */
    public static FtcTrajectory generate(Pose2d from, Pose2d to, Limits lim) throws IOException
    {
        if (lim.maxSpeed <= 0 || lim.maxAccel <= 0 || lim.maxOmega <= 0 || lim.maxAlpha <= 0 || lim.dt <= 0)
            throw new IOException("limites du generateur invalides (toutes doivent etre > 0)");
        double dx = to.xMeters - from.xMeters, dy = to.yMeters - from.yMeters;
        double d = Math.hypot(dx, dy);
        double dth = FtcTrajectory.angleDiff(to.headingRadians, from.headingRadians);
        double ux = d > 1e-9 ? dx / d : 0, uy = d > 1e-9 ? dy / d : 0, sg = Math.signum(dth), ad = Math.abs(dth);

        // synchronization: both profiles last the duration of the slower one
        double T = Math.max(minTime(d, lim.maxSpeed, lim.maxAccel), minTime(ad, lim.maxOmega, lim.maxAlpha));
        int steps = Math.max(2, (int) Math.ceil(T / lim.dt - 1e-9));
        T = steps * lim.dt; // duration = whole number of steps: last row at exactly t = T
        double v = cruiseFor(d, T, lim.maxAccel), w = cruiseFor(ad, T, lim.maxAlpha);

        int n = steps + 1;
        double[][] c = new double[FtcTrajectory.COLUMNS.length][n];
        double[] pt = new double[3], pr = new double[3];
        for (int i = 0; i < n; i++)
        {
            double t = i == n - 1 ? T : i * lim.dt;
            profile(t, v, lim.maxAccel, T, pt);
            profile(t, w, lim.maxAlpha, T, pr);
            // last row: exact target, zero velocity/acceleration (no rounding residue)
            if (i == n - 1) { pt[0] = d; pr[0] = ad; pt[1] = pt[2] = pr[1] = pr[2] = 0; }
            c[0][i] = t;
            c[1][i] = from.xMeters + ux * pt[0];
            c[2][i] = from.yMeters + uy * pt[0];
            c[3][i] = FtcTrajectory.wrap(from.headingRadians + sg * pr[0]);
            c[4][i] = ux * pt[1]; c[5][i] = uy * pt[1]; c[6][i] = sg * pr[1];
            c[7][i] = ux * pt[2]; c[8][i] = uy * pt[2]; c[9][i] = sg * pr[2];
        }
        Map<String, String> h = new HashMap<>();
        h.put("format", "pathplanner-ftc-trajectory");
        h.put("version", "1");
        h.put("mecanum", "true");
        h.put("source", "generateur G1 (a la volee)");
        h.put("path_crc32", "GENERE");
        h.put("start_pose", String.format(Locale.ROOT, "%.6f,%.6f,%.6f", from.xMeters, from.yMeters, FtcTrajectory.wrap(from.headingRadians)));
        h.put("end_pose", String.format(Locale.ROOT, "%.6f,%.6f,%.6f", to.xMeters, to.yMeters, FtcTrajectory.wrap(to.headingRadians)));
        h.put("total_time_s", String.format(Locale.ROOT, "%.6f", T));
        h.put("dt_s", String.format(Locale.ROOT, "%.6f", lim.dt));
        h.put("limits", String.format(Locale.ROOT, "v %.3f m/s, a %.3f m/s2, w %.1f deg/s, alpha %.1f deg/s2",
                lim.maxSpeed, lim.maxAccel, Math.toDegrees(lim.maxOmega), Math.toDegrees(lim.maxAlpha)));
        return FtcTrajectory.fromArrays(h, c);
    }

    /**
     * Generates, then, while 'feasible' refuses, lowers speed and angular speed (x0.85 per attempt, 12 attempts max,
     * i.e. down to about 14 % of the limits) until the trajectory is feasible. Throws IOException otherwise.
     * This is what makes a GOTO "slow down automatically if it asks for too much power".
     */
    public static FtcTrajectory generateFeasible(Pose2d from, Pose2d to, Limits lim, Feasibility feasible) throws IOException
    {
        String why = null;
        double k = 1.0;
        for (int i = 0; i < 12; i++, k *= 0.85)
        {
            FtcTrajectory t = generate(from, to, lim.scaled(k));
            why = feasible == null ? null : feasible.check(t);
            if (why == null) return t;
        }
        throw new IOException("aucune trajectoire realisable vers la cible meme a " + Math.round(k / 0.85 * 100) + " % des limites : " + why);
    }
}
