package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * BIOBUZZ field (Competition Manual TU12): alliance colour, start pose and HIVE cells, in the FIELD FRAME below.
 *
 * <h2>Field frame used by the robot code</h2>
 * Origin = centre of the field, on the tiles. Standing at the AUDIENCE side and looking into the field:
 * <ul>
 *   <li>+X = away from the audience (towards the rear wall);</li>
 *   <li>+Y = to the left = towards the RED alliance area (manual 9.5: red area on the left from the audience;
 *       G304: red side = tile columns A, B, C);</li>
 *   <li>heading 0 = facing +X, counter-clockwise positive (same convention as the odometry).</li>
 * </ul>
 * Field: 3.6575 m x 3.6575 m inside the walls (manual 9.2), so the walls are at X, Y = +/- 1.829 m.
 *
 * <h2>HIVE cells (ESTIMATES, from the manual text, without its figures)</h2>
 * <ul>
 *   <li>The HIVE structure is at the centre of the field (9.6); the frame base is 1.2565 m wide x 0.9895 m deep.</li>
 *   <li>Each HIVE has 2 CELLS 0.478 m apart (9.6.2): one on the audience side, one on the rear side (AprilTags 9.9:
 *       red 34-37 audience / 30-33 rear, blue 38-41 audience / 42-45 rear) -> cells at X = -/+ 0.239 m.</li>
 *   <li>The red and blue HIVES hang side by side on the crossbar: Y = +/- {@link #HIVE_HALF_SPACING_M} (estimate).
 *       The red HIVE is on the red side (+Y): confirmed by the team on 05/12/2026.</li>
 * </ul>
 * Target point = centre of the cell projected on the tiles (the distance table was measured horizontally).
 */
public final class BiobuzzField
{
    private BiobuzzField() {}

    public enum Alliance { RED, BLUE }

    /** Chosen at TeleOp INIT (Circle/B = red, Square/X = blue). Kept between OpModes of the same app session. */
    private static volatile Alliance alliance = Alliance.RED;

    public static Alliance alliance() { return alliance; }
    public static void setAlliance(Alliance a) { if (a != null) alliance = a; }

    // ------------------------------------------------------------------ start pose (EDIT HERE)
    /** TeleOp start pose of the robot centre when the autonomous did not hand one over: {x (m), y (m), heading (deg)}.
     *  Robot (18 in. max, so centre 0.229 m from the wall) against its alliance wall, facing into the field. Blue =
     *  red turned 180 deg around the field centre (x, y -> -x, -y), as the field is (gardens in opposite corners).
     *  Measure your real spot and write it here. */
    public static final double[] START_RED = {-0.914, 1.600, -90.0};
    public static final double[] START_BLUE = {0.914, -1.600, 90.0};

    /** Start pose of the selected alliance (field frame, radians). */
    public static Pose2d startPose()
    {
        double[] s = alliance == Alliance.RED ? START_RED : START_BLUE;
        return new Pose2d(s[0], s[1], Math.toRadians(s[2]));
    }

    // ------------------------------------------------------------------ HIVE cells
    /** Half distance between the two cells of a HIVE (m): 0.478 / 2. */
    public static final double CELL_HALF_SPACING_M = 0.239;
    /** Lateral position of each HIVE from the field centre line (m), ESTIMATE: two cells 0.508 m wide side by side in
     *  a 1.2565 m wide frame. */
    public static final double HIVE_HALF_SPACING_M = 0.30;
    /** Red HIVE on the red side of the field (+Y): confirmed by the team on 05/12/2026. */
    public static final boolean RED_HIVE_ON_RED_SIDE = true;
    /** Hysteresis on the field centre line (m) before the target switches to the other cell. */
    public static final double SIDE_HYSTERESIS_M = 0.10;

    /** Y of the HIVE of an alliance (m). */
    public static double hiveY(Alliance a)
    {
        double redY = RED_HIVE_ON_RED_SIDE ? HIVE_HALF_SPACING_M : -HIVE_HALF_SPACING_M;
        return a == Alliance.RED ? redY : -redY;
    }

    /** Cell of the selected alliance on the given side: rear = true -> X = +0.239 m, audience -> X = -0.239 m.
     *  Returns {x, y}. */
    public static double[] cell(boolean rear)
    {
        return new double[]{rear ? CELL_HALF_SPACING_M : -CELL_HALF_SPACING_M, hiveY(alliance)};
    }

    /** Which cell to aim at for a robot at {@code x} (m): its own half of the field, with hysteresis around X = 0.
     *  {@code wasRear} = current choice. */
    public static boolean rearSide(double x, boolean wasRear)
    {
        return wasRear ? x > -SIDE_HYSTERESIS_M : x > SIDE_HYSTERESIS_M;
    }
}
