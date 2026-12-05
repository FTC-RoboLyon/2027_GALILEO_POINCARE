package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * Latest robot pose, published by the OpMode loop (one line after the drivetrain update) and read by the mechanisms
 * that need it (Shooter: distance and bearing to the goal). A pose older than the reader's limit is ignored, so a
 * stopped publisher (OpMode without odometry, localizer in error) never leaves a stale pose in use.
 *
 * <p>Statics survive between OpModes: {@link #clear()} is called by the Shooter at init.</p>
 */
public final class RobotPose
{
    private RobotPose() {}

    private static volatile double x, y, heading;
    private static volatile long stampNs = Long.MIN_VALUE;

    /** Called every loop by the OpMode, after the localizer update. Field frame, metres, radians (CCW +). */
    public static void publish(Pose2d p)
    {
        if (p == null) return;
        x = p.xMeters;
        y = p.yMeters;
        heading = p.headingRadians;
        stampNs = System.nanoTime();
    }

    /** Forgets the pose (start of an OpMode). */
    public static void clear() { stampNs = Long.MIN_VALUE; }

    /** Latest pose if younger than {@code maxAgeS}, else null. */
    public static Pose2d latest(double maxAgeS)
    {
        long t = stampNs;
        if (t == Long.MIN_VALUE || (System.nanoTime() - t) * 1e-9 > maxAgeS) return null;
        return new Pose2d(x, y, heading);
    }
}
