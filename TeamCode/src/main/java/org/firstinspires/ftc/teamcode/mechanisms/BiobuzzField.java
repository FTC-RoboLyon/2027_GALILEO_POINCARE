package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * BIOBUZZ field (Competition Manual TU12): alliance colour, start pose and HIVE cells, in the OFFICIAL FTC field
 * coordinate system ("FTC Field Coordinate System Definition" rev 1.0.0).
 *
 * <h2>FTC field frame</h2>
 * Reference = the RED WALL, the perimeter wall next to the red Alliance Station. In BIOBUZZ the red area is on the
 * LEFT as seen from the audience (manual 9.5), so the red wall is the left wall from the audience. Standing outside
 * the red wall, at its centre, looking at the centre of the field:
 * <ul>
 *   <li>origin = centre of the field, on the tiles;</li>
 *   <li>+X = to the right, parallel to the red wall = towards the AUDIENCE;</li>
 *   <li>+Y = away from the red wall = towards the BLUE wall;</li>
 *   <li>heading 0 = facing +X (the audience), counter-clockwise positive seen from above (same as the odometry).</li>
 * </ul>
 * Field: 3.6575 m inside the walls (manual 9.2): walls at X, Y = +/- 1.829 m.
 *
 * <h2>HIVE cells (estimates from the manual text)</h2>
 * <ul>
 *   <li>HIVE structure at the centre of the field (9.6).</li>
 *   <li>Each HIVE has 2 CELLS 0.478 m apart (9.6.2), one on the audience side and one on the rear side (AprilTags
 *       9.9) -> audience cell at X = +0.239 m, rear cell at X = -0.239 m.</li>
 *   <li>The two HIVES hang side by side, Y = -/+ {@link #HIVE_HALF_SPACING_M} (estimate): red HIVE on the red side
 *       (-Y), confirmed by the team on 05/12/2026; blue HIVE on the blue side (+Y).</li>
 * </ul>
 * Checked on the TeleOp log of 05/12/2026 (MecanumTeleOp_20261205_170526): with these positions the drivers' aim at
 * the 29 shots fired towards the HIVE averages -2.4 deg from the computed bearing, spread 15 deg (it was 26 to 47 deg
 * off with the previous, non-FTC frame).
 *
 * <p>Target point = centre of the cell projected on the tiles (the distance table was measured horizontally).</p>
 */
public final class BiobuzzField
{
    private BiobuzzField() {}

    public enum Alliance { RED, BLUE }

    /** Chosen at TeleOp INIT (Circle/B = red, Square/X = blue). Kept between OpModes of the same app session. */
    private static volatile Alliance alliance = Alliance.RED;

    public static Alliance alliance() { return alliance; }
    public static void setAlliance(Alliance a) { if (a != null) alliance = a; }

    // ------------------------------------------------------------------ start pose (EDIT HERE, FTC frame)
    /** TeleOp start pose of the robot centre when the autonomous did not hand one over: {X (m), Y (m), heading (deg)},
     *  FTC frame. Robot 18 in. max, so its centre is 0.229 m from the wall it touches.
     *  BLUE: against the audience wall, blue half, facing the rear (simulation view of 06/12/2026).
     *  RED: the same spot turned 180 deg around the field centre (the field is point-symmetric: gardens in opposite
     *  corners) -> against the rear wall, red half, facing the audience. TO CHECK on your real red start. */
    public static final double[] START_RED = {-1.600, -0.913, 0.0};
    public static final double[] START_BLUE = {1.600, 0.913, 180.0};

    /** Start pose of the selected alliance (FTC frame, radians). */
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
    /** Hysteresis on the field centre line (m) before the target switches to the other cell. */
    public static final double SIDE_HYSTERESIS_M = 0.10;

    /** Y of the HIVE of an alliance (m): red on the red side (-Y), blue on the blue side (+Y). */
    public static double hiveY(Alliance a) { return a == Alliance.RED ? -HIVE_HALF_SPACING_M : HIVE_HALF_SPACING_M; }

    /** Cell of the selected alliance: rear = true -> rear cell (X = -0.239 m), false -> audience cell (X = +0.239 m).
     *  Returns {x, y}. */
    public static double[] cell(boolean rear)
    {
        return new double[]{rear ? -CELL_HALF_SPACING_M : CELL_HALF_SPACING_M, hiveY(alliance)};
    }

    /** True when {@code x} is in the rear half of the field (X &lt; 0 in the FTC frame). */
    public static boolean rearHalf(double x) { return x < 0; }

    /** Which cell to aim at for a shooter at {@code x} (m): its own half of the field, with hysteresis around X = 0.
     *  {@code wasRear} = current choice. */
    public static boolean rearSide(double x, boolean wasRear)
    {
        return wasRear ? x < SIDE_HYSTERESIS_M : x < -SIDE_HYSTERESIS_M;
    }
}
