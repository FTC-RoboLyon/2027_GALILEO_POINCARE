/*******************************************************************************
 *
 * File        : SimMecanumPlant.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Simple mecanum base model for dry runs (on the robot, motors off) and PC tests:
 *               power -> wheel speed (kS, kV, first-order lag), mecanum kinematics, field pose integration.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * Plant model used to rehearse a path without moving (follow.simulate = true) and by the PC tests.
 *
 * <p>Per wheel: effective voltage u = power * Vbat / Vnominal; steady-state speed = (u - sgn(u) kS) / kV outside the
 * dead band |u| &lt;= kS (inverse of the feedforward model); first-order lag with time constant tau
 * (w += (target - w) * dt / tau). The chassis velocity comes from the forward mecanum kinematics, and the pose is
 * integrated with the mid-point heading (second-order accurate while turning).</p>
 *
 * <p>What it represents: dead band kS, gain kV, lag tau, battery voltage, a blocked robot ({@code blocked}).
 * What it does NOT represent: roller slip, rotational inertia, localization error. A path that fails in
 * simulation will fail on the robot; the converse is not guaranteed.</p>
 */
public final class SimMecanumPlant
{
    public double kS = 0.06, kV = 0.80, tau = 0.08, nominalVoltage = 12.0, lever = 0.375;
    /** P2: fraction of the kinematic lateral speed really achieved (1 = ideal rollers; robot 5553 measured ~0.69). */
    public double lateralEfficiency = 1.0;
    public boolean blocked = false;
    private double x, y, th;
    private final double[] w = new double[4];

    public SimMecanumPlant(Pose2d start)
    {
        reset(start);
    }

    public void reset(Pose2d p)
    {
        x = p.xMeters; y = p.yMeters; th = p.headingRadians;
        for (int i = 0; i < 4; i++) w[i] = 0;
    }

    /** Advances the model by dt. powers FL, FR, RL, RR (same conventions as MecanumTrajectoryFollower). */
    public void step(double[] powers, double dt, double battery)
    {
        for (int i = 0; i < 4; i++)
        {
            double u = powers[i] * battery / nominalVoltage;
            double target = (blocked || Math.abs(u) <= kS) ? 0 : (u - Math.signum(u) * kS) / kV;
            w[i] += (target - w[i]) * Math.min(1.0, dt / tau);
        }
        double vx = (w[0] + w[1] + w[2] + w[3]) / 4, vy = lateralEfficiency * (-w[0] + w[1] + w[2] - w[3]) / 4, om = (-w[0] + w[1] - w[2] + w[3]) / (4 * lever);
        double mid = th + om * dt / 2;
        x += (Math.cos(mid) * vx - Math.sin(mid) * vy) * dt;
        y += (Math.sin(mid) * vx + Math.cos(mid) * vy) * dt;
        th = Math.IEEEremainder(th + om * dt, 2 * Math.PI);
    }

    public Pose2d pose() { return new Pose2d(x, y, th); }
}
