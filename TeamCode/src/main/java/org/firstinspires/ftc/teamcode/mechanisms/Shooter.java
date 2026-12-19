package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.NamedActions;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Flywheel shooter, COMPETITION version: the wheel speed is a linear interpolation (lerp) of the distance between the
 * SHOOTER and the CELL of our HIVE.
 *
 * <h2>How the speed is found, every loop</h2>
 * <ol>
 *   <li>Robot pose (field frame, {@link BiobuzzField}) published by the OpMode ({@link RobotPose}).</li>
 *   <li>Shooter centre = robot geometric centre + {@link #SHOOTER_OFFSET_X_M}, {@link #SHOOTER_OFFSET_Y_M} turned by the
 *       heading.</li>
 *   <li>Target = cell of our alliance's HIVE (colour chosen at TeleOp INIT) on the half of the field where the shooter
 *       is: audience half -> audience cell, rear half -> rear cell (hysteresis 0.10 m on the centre line).</li>
 *   <li>Distance = norm of the vector shooter -&gt; cell; speed = lerp of {@link #DISTANCE_TABLE} (clamped to its
 *       ends) + driver correction.</li>
 *   <li>Wheel loop: hub velocity PIDF, P = {@link #KP}, no I, kF computed for the target and the battery
 *       ({@link #feedforwardF}). Feeding only while the wheel is at speed; the intake follows the feeder.</li>
 * </ol>
 * No pose (odometry stopped): the last valid distance is kept; none yet: the middle of the table.
 *
 * <h2>Buttons (gamepad 1)</h2>
 * <ul>
 *   <li>L2 held = FIRE: wheel at speed, then feeder + intake only while at speed. R2 held = wheel only.</li>
 *   <li>Triangle (y) = keep the wheel spinning (toggle).</li>
 *   <li>D-pad right / left = correction +50 / -50 RPM. D-pad up / down = feeder forward / reverse by hand.</li>
 * </ul>
 * Autonomous named commands: "Tir" (spin up, gated feed for {@link #FEED_S}, forced after {@link #SPINUP_MAX_S}),
 * "ShooterOn", "ShooterOff". The autonomous does not publish its pose: it fires at the middle of the table.
 */
public final class Shooter implements Mechanism
{
    // ------------------------------------------------------------------ hardware
    public static final String MOTOR = "shooterMotor", FEEDER = "feederMotor";
    public static final double TICKS_PER_REV = 28;
    public static final double MAX_RPM = 6000;

    // ------------------------------------------------------------------ geometry and distance -> speed
    /** Centre of the shooter relative to the robot's geometric centre (the odometry reference point), in the ROBOT
     *  frame (m): X forward, Y to the left. Measured 05/12/2026: the robot centre is 64 mm in front of the shooter
     *  centre -> shooter at (-0.064, 0). */
    public static final double SHOOTER_OFFSET_X_M = -0.064, SHOOTER_OFFSET_Y_M = 0.0;
    /** Direction the balls leave, relative to the robot's front (rad): 0 = shooter fires forward. */
    public static final double SHOOTER_HEADING_OFFSET_RAD = 0.0;

    /** {distance SHOOTER CENTRE -> goal centre, horizontal (m), motor RPM}, measured 05/12/2026 with the distance
     *  bench, directly from the shooter centre: the table is already in the distance the lerp uses, no conversion.
     *  Sorted by distance. */
    public static final double[][] DISTANCE_TABLE = {
            {0.75, 3150},
            {1.00, 3200},
            {1.25, 3350},
            {1.50, 3500},
            {1.75, 3850},
    };

    /** Motor RPM for a shooter -> cell distance (m): linear interpolation, clamped to the table ends. */
    public static double rpmForDistance(double distanceM)
    {
        double[][] t = DISTANCE_TABLE;
        if (distanceM <= t[0][0]) return t[0][1];
        for (int i = 1; i < t.length; i++)
            if (distanceM <= t[i][0])
                return t[i - 1][1] + (distanceM - t[i - 1][0]) / (t[i][0] - t[i - 1][0]) * (t[i][1] - t[i - 1][1]);
        return t[t.length - 1][1];
    }

    /** A pose older than this is not used (s). */
    public static final double POSE_MAX_AGE_S = 0.25;
    /** Target rounded to this step (RPM): no hub command every loop for millimetre moves. */
    public static final double RPM_STEP = 25;
    /** Beyond the table ends by more than this (m), the status line warns OUT OF TABLE. */
    public static final double TABLE_MARGIN_M = 0.10;
    /** Aim error shown as OK below this (deg). */
    public static final double AIM_OK_DEG = 2.0;
    public static final double TRIM_STEP = 50, TRIM_MAX = 500;

    // ------------------------------------------------------------------ wheel loop
    /** Hub output to hold v ticks/s: u = FF_KV * v + FF_KS (hub units, 32767 = full), at FF_VREF volts.
     *  Fitted on the bench of 05/12/2026 (WPILOG 122600); the full-power point falls within 1 % of the line. */
    public static final double FF_KV = 11.87, FF_KS = 3549, FF_VREF = 13.48;
    public static final double KP = 23;
    /** kF is sent again when the target moves by more than this (RPM) or the battery by more than 1 %. */
    private static final double FF_RESEND_RPM = 100, FF_RESEND_FRAC = 0.01, FF_CHECK_S = 0.2;

    /** kF (hub units) for a target (ticks/s) at a battery voltage (V). */
    public static double feedforwardF(double ticks, double volts)
    {
        double v = volts > 6 ? volts : FF_VREF;   // bad read -> model voltage
        return (FF_KV + FF_KS / Math.max(ticks, 100)) * FF_VREF / v;
    }

    // ------------------------------------------------------------------ fire gate, shot counter, feeder
    /** Fire allowed when |error| <= TOL_IN for SETTLE_S; refused again beyond TOL_OUT. Above the target, also
     *  {@link #tolHigh}. */
    public static final double TOL_IN = 0.03, TOL_OUT = 0.05, SETTLE_S = 0.08;
    /** Gate ABOVE the target (19/12/2026). On 12/12/2026 the wheel was fed while still slowing down after the robot
     *  had come closer (+2.5 to +4 %): at about 1 m the table is flat (50 rpm for 25 cm), so these balls flew 15 to
     *  60 cm too long. Above the target the gate now uses the speed averaged over RPM_FILTER_S (the hub reads in
     *  steps of about 43 rpm) and allows at most RANGE_TOL_HIGH_M of extra range at the local table slope, kept
     *  between TOL_HIGH_MIN (measurement resolution) and TOL_IN (old gate). Below the target nothing changes. */
    public static final double RPM_FILTER_S = 0.1, RANGE_TOL_HIGH_M = 0.10, TOL_HIGH_MIN = 0.015;

    /** Table slope (rpm per metre) at a distance; the end segments are extended beyond the table. */
    public static double tableSlope(double distanceM)
    {
        double[][] t = DISTANCE_TABLE;
        int i = 1;
        while (i < t.length - 1 && distanceM > t[i][0]) i++;
        return (t[i][1] - t[i - 1][1]) / (t[i][0] - t[i - 1][0]);
    }

    /** Largest speed error ABOVE the target (fraction) that opens the gate at this distance and target. */
    public static double tolHigh(double distanceM, double targetRpm)
    {
        if (!(targetRpm > 0) || Double.isNaN(distanceM)) return TOL_IN;
        double frac = RANGE_TOL_HIGH_M * Math.max(0.0, tableSlope(distanceM)) / targetRpm;
        return Math.max(TOL_HIGH_MIN, Math.min(TOL_IN, frac));
    }
    /** A drop of DIP below the wheel's speed between balls = one ball (counter, log only). */
    public static final double DIP = 0.035;
    private static final double BASE_TAU_S = 0.3, REARM_FRAC = 0.75, REARM_S = 0.1;
    /** Feeder power that pushes balls into the wheel. */
    public static final double FEED_POWER = -1.0;
    /** Intake power while the feeder pushes (intake FORWARD; direction checked on the robot 05/12/2026). */
    public static final double INTAKE_FEED_POWER = -1.0;
    /** Anti-pinch: the feeder keeps pushing this long after the gate closes, so no ball stays half-engaged (s). */
    public static final double FEED_COMMIT_S = 0.12;

    // ------------------------------------------------------------------ volleys (2-3 balls per push, 09/12/2026)
    // The geometry lets 2 to 3 balls through per push, about 0.1 s apart: on 09/12 each push dropped the wheel by
    // 10 to 19 % (one ball on the bench: 4.9 %), so the 2nd and 3rd balls left 5 to 15 % slower and fell short.
    // Two levers, both adjustable here:
    /** Feeder (and intake) power scale while the wheel is spinning: slower feed = more time between the balls of a
     *  volley for the wheel to recover. 1 = as before (default: the boost alone keeps balls 2 and 3 within 1 % in the
     *  simulation). 0.7 stalled the feeder on 11/12/2026: keep 1.0. */
    public static final double FIRE_FEED_SCALE = 1.0;
    /** Volley boost: while feeding and for BOOST_HOLD_S after, the code drives the wheel itself: FULL power as soon as
     *  the speed is BOOST_BAND below the target, the feedforward power otherwise (never braking). The hub velocity
     *  loop (P 23) only adds about 5 % power for a 5 % drop: recovery took 0.45 s, longer than the gap between balls.
     *  false = hub velocity loop only, as before. [H] */
    public static final boolean VOLLEY_BOOST = true;
    public static final double BOOST_BAND = 0.02, BOOST_HOLD_S = 0.5;

    /** Feed scale used now (read by the Intake for its D-pad up feed): FIRE_FEED_SCALE while the wheel spins, else 1. */
    private static volatile double feedScaleNow = 1.0;
    public static double feedScale() { return feedScaleNow; }

    /** Feedforward output (fraction of full power) to hold a target (ticks/s) at a battery voltage, from the model. */
    public static double feedforwardPower(double ticks, double volts)
    {
        double v = volts > 6 ? volts : FF_VREF;
        return Math.min(1.0, (FF_KV * ticks + FF_KS) / 32767.0 * FF_VREF / v);
    }
    /** Autonomous "Tir": max wait for the wheel, then feed duration (s). */
    public static final double SPINUP_MAX_S = 2.0, FEED_S = 1.5;

    /** Intake command matching a feeder command (same direction, 0 when the feeder is stopped). */
    public static double intakeFor(double feederPower) { return feederPower * (INTAKE_FEED_POWER / FEED_POWER); }

    // Link to the Intake mechanism: last intake command and its time; ignored by the Intake when too old.
    static final double LINK_MAX_AGE_S = 0.25;
    private static volatile double linkIntake = 0, linkTime = -1;

    /** Intake command requested by the shooter at time {@code now}, 0 if none or too old. */
    static double intakeRequest(double now)
    {
        double t = linkTime;
        return t >= 0 && now - t >= 0 && now - t <= LINK_MAX_AGE_S ? linkIntake : 0;
    }

    // ------------------------------------------------------------------ state
    private DcMotorEx motor;
    private DcMotor feeder;
    private RealtimeLogger log;
    private VoltageCompensator battery;

    // commands
    private double trim = 0;
    private boolean spin = false, keepSpinning = false, autoFeed = false, forceFeed = false;
    private boolean manualFeed = false, manualReverse = false;

    // target cell, distance and aim
    private boolean rearCell = false, sideKnown = false, poseOk = false;
    private double cellX = Double.NaN, cellY = Double.NaN;
    private double distance = Double.NaN, lastDistance = Double.NaN, aimErrDeg = Double.NaN;

    // wheel
    private boolean velocityMode = false;
    private double sentTicks = Double.NaN, kF = 0, kFSentTicks = Double.NaN, kFSentVolts = Double.NaN;
    private double volts = FF_VREF, ffCheckAt = -1;
    private double target = 0, rpm = 0;

    // gate, counter, feeder
    private boolean gateOpen = false;
    private double inTolSince = -1;
    private double rpmFiltered = 0, lastGateT = -1, tolHighNow = TOL_IN;
    private int shots = 0;
    private boolean dipArmed = false;
    private double baseRpm = 0, countTarget = 0, rearmSince = -1, lastPeriodic = -1;
    private double feedPower = 0, commitUntil = -1;
    // volley boost and statistics
    private boolean ownControl = false, boosting = false, inVolley = false;
    private double volleyUntil = -1, ownPower = Double.NaN, volleyStartRpm = 0, volleyMinRpm = 0, volleyTarget = 0;
    private double volleyDistance = Double.NaN;
    private int volleys = 0;

    private final EdgeDetector yBtn = new EdgeDetector();
    /** Boost and feed scale are fixed by the code in match (12/12/2026): no gamepad button changes them. */
    private final boolean boostEnabled = VOLLEY_BOOST;
    private final double feedScaleSetting = FIRE_FEED_SCALE;
    private double lastVolleyDrop = Double.NaN;
    /** Operator rumble when the wheel becomes ready to fire (gate opens): one 200 ms pulse, at most every
     *  READY_RUMBLE_MIN_S. Gamepads without rumble (e.g. Logitech F310) ignore it. */
    public static final int READY_RUMBLE_MS = 200;
    public static final double READY_RUMBLE_MIN_S = 0.5;
    private boolean wasReady = false;
    private double lastRumble = -1;

    @Override public String name() { return "Shooter"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        linkIntake = 0; linkTime = -1;   // nothing left from a previous OpMode
        feedScaleNow = 1.0;
        RobotPose.clear();
        this.log = log;
        battery = new VoltageCompensator(hw, 12.0, 0.1, 0.2);   // 10 Hz, filtered
        volts = battery.getVoltage();
        motor = hw.get(DcMotorEx.class, MOTOR);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        coast();
        feeder = hw.get(DcMotor.class, FEEDER);
        feeder.setDirection(DcMotor.Direction.REVERSE);
        feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // plain power
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // a stopped feeder must not hold a pinched ball
        feeder.setPower(0);

        NamedActions.register("ShooterOn", () -> instant("ShooterOn", true));
        NamedActions.register("ShooterOff", () -> instant("ShooterOff", false));
        NamedActions.register("Tir", () -> new SequenceRunner.Action()
        {
            double t0, tFeed = -1;
            public String name() { return "Tir"; }
            public void start(double now) { spin = true; autoFeed = false; forceFeed = false; t0 = now; tFeed = -1; }
            public boolean update(double now)
            {
                if (tFeed < 0)
                {
                    if (gateOpen) { tFeed = now; autoFeed = true; }
                    else if (now - t0 > SPINUP_MAX_S) { tFeed = now; autoFeed = true; forceFeed = true; }   // give up waiting
                    else return false;
                }
                if (now - tFeed < FEED_S) return false;
                autoFeed = false; forceFeed = false; spin = false;
                return true;
            }
        });
    }

    private SequenceRunner.Action instant(String n, boolean on)
    {
        return new SequenceRunner.Action()
        {
            public String name() { return n; }
            public void start(double now) { spin = on; }
            public boolean update(double now) { return true; }
        };
    }

    // ------------------------------------------------------------------ driver

    @Override
    public void teleop(Gamepad driver, Gamepad operator)
    {
        // haptic: the operator feels when the wheel reaches its target (fire gate opens), so he can feed
        double tNow = System.nanoTime() * 1e-9;
        boolean readyNow = gateOpen && target > 0;
        if (readyNow && !wasReady && (lastRumble < 0 || tNow - lastRumble >= READY_RUMBLE_MIN_S))
        {
            operator.rumble(1.0, 1.0, READY_RUMBLE_MS);
            lastRumble = tNow;
        }
        wasReady = readyNow;
        if (yBtn.rising(driver.y)) { keepSpinning = !keepSpinning; log.event("Mech", "Shooter : maintien " + (keepSpinning ? "ON" : "OFF")); }
        boolean fire = operator.left_trigger > 0.5;
        spin = fire || operator.right_trigger > 0.5 || keepSpinning;
        autoFeed = fire;
        forceFeed = false;
        manualFeed = operator.dpad_up;
        manualReverse = !manualFeed && operator.dpad_down;
        // No speed correction in match (12/12/2026): the speed comes from the distance table only, trim stays 0.
    }

    /** Aim at the other cell of our HIVE when it is this much closer to the shooter's direction (deg), back to the
     *  own-half cell when the margin falls below CELL_KEEP_DEG. */
    public static final double CELL_SWITCH_DEG = 10.0, CELL_KEEP_DEG = 5.0;
    private boolean ownRear = false, otherCell = false;

    /** Signed angle (deg) between the shooter direction {@code h} and the bearing from (sx, sy) to {@code cell}. */
    private static double bearingErrDeg(double[] cell, double sx, double sy, double h)
    {
        return Math.toDegrees(wrap(Math.atan2(cell[1] - sy, cell[0] - sx) - h));
    }

    // ------------------------------------------------------------------ loop

    @Override
    public void periodic(double now)
    {
        // 1. Shooter centre, target cell (our colour; own half, unless the shooter clearly points at the other cell)
        Pose2d p = RobotPose.latest(POSE_MAX_AGE_S);
        poseOk = p != null;
        if (poseOk)
        {
            double c = Math.cos(p.headingRadians), sn = Math.sin(p.headingRadians);
            double sx = p.xMeters + c * SHOOTER_OFFSET_X_M - sn * SHOOTER_OFFSET_Y_M;
            double sy = p.yMeters + sn * SHOOTER_OFFSET_X_M + c * SHOOTER_OFFSET_Y_M;
            // Target: the cell of our half of the field (hysteresis 0.10 m), unless the shooter points CLEARLY at the
            // other cell (CELL_SWITCH_DEG closer in bearing; released below CELL_KEEP_DEG). On 11/12 the drivers shot
            // from the rear half at the audience cell (it was up): the side rule alone computed 1.03 m instead of about
            // 1.38 m. When both cells are in line with the shooter, the bearings are alike and the own-half cell stays.
            ownRear = sideKnown ? BiobuzzField.rearSide(sx, ownRear) : BiobuzzField.rearHalf(sx);
            // 12/12/2026: the shooter is on the turret (axis = shooter centre): its heading = robot + turret angle
            // (0 while the turret is not calibrated). The shooter centre does not move.
            double h = p.headingRadians + SHOOTER_HEADING_OFFSET_RAD + Turret.shooterAngleRad();
            double eOwn = Math.abs(bearingErrDeg(BiobuzzField.cell(ownRear), sx, sy, h));
            double eOther = Math.abs(bearingErrDeg(BiobuzzField.cell(!ownRear), sx, sy, h));
            otherCell = otherCell ? eOther < eOwn - CELL_KEEP_DEG : eOther < eOwn - CELL_SWITCH_DEG;
            boolean rear = otherCell ? !ownRear : ownRear;
            if (sideKnown && rear != rearCell) log.event("Mech", "Shooter : cible = cellule " + (rear ? "FOND" : "PUBLIC"));
            rearCell = rear;
            sideKnown = true;
            double[] cell = BiobuzzField.cell(rearCell);
            cellX = cell[0];
            cellY = cell[1];
            double dx = cellX - sx, dy = cellY - sy;
            distance = Math.hypot(dx, dy);
            lastDistance = distance;
            aimErrDeg = Math.toDegrees(wrap(Math.atan2(dy, dx) - h));
        }
        else { distance = Double.NaN; aimErrDeg = Double.NaN; }

        // 2. Target speed: lerp of the distance (last valid one without a pose, middle of the table if none yet)
        double d = !Double.isNaN(lastDistance) ? lastDistance : DISTANCE_TABLE[DISTANCE_TABLE.length / 2][0];
        double wanted = Math.round((rpmForDistance(d) + trim) / RPM_STEP) * RPM_STEP;
        target = spin ? Math.max(0, Math.min(MAX_RPM, wanted)) : 0;

        // 3. Wheel command. Volley in progress (feeding, or less than BOOST_HOLD_S after): our own control, full power
        //    below the band, feedforward otherwise. Else: hub velocity loop (feedforward re-sent on a large target change
        //    or a battery change).
        rpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
        if (now >= ffCheckAt) { volts = battery.getVoltage(); ffCheckAt = now + FF_CHECK_S; }
        boolean boostNow = boostEnabled && target > 0 && now < volleyUntil;
        if (boostNow)
        {
            if (!ownControl)
            {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                ownControl = true;
                velocityMode = false;
                sentTicks = Double.NaN;
                ownPower = Double.NaN;
            }
            double ticks = target * TICKS_PER_REV / 60.0;
            boosting = rpm < target * (1 - BOOST_BAND);
            double pw = boosting ? 1.0 : feedforwardPower(ticks, volts);
            if (pw != ownPower) { motor.setPower(pw); ownPower = pw; }
        }
        else if (target > 0)
        {
            boosting = false;
            if (ownControl) { ownControl = false; velocityMode = false; }   // back to the hub loop just below
            if (!velocityMode)
            {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                kFSentTicks = Double.NaN;
                velocityMode = true;
            }
            double ticks = target * TICKS_PER_REV / 60.0;
            if (Double.isNaN(kFSentTicks) || Math.abs(ticks - kFSentTicks) > FF_RESEND_RPM * TICKS_PER_REV / 60.0
                    || Math.abs(volts - kFSentVolts) > FF_RESEND_FRAC * kFSentVolts)
            {
                kF = feedforwardF(ticks, volts);
                motor.setVelocityPIDFCoefficients(KP, 0, 0, kF);
                kFSentTicks = ticks;
                kFSentVolts = volts;
            }
            if (ticks != sentTicks) { motor.setVelocity(ticks); sentTicks = ticks; }
        }
        else { boosting = false; if (velocityMode || ownControl) coast(); }

        // 4. Fire gate (hysteresis). Below the target: raw speed, as before. Above: also the averaged speed must stay
        //    under tolHigh() (opening) / tolHigh() + (TOL_OUT - TOL_IN) (closing). Never looser than the old gate.
        double gdt = lastGateT < 0 ? 0 : Math.max(0.0, now - lastGateT);
        lastGateT = now;
        rpmFiltered = target > 0 && gdt > 0 ? rpmFiltered + (rpm - rpmFiltered) * Math.min(1.0, gdt / RPM_FILTER_S) : rpm;
        double err = target > 0 ? (rpm - target) / target : 0;   // > 0 = too fast
        double errF = target > 0 ? (rpmFiltered - target) / target : 0;
        tolHighNow = tolHigh(d, target);
        boolean inBand = Math.abs(err) <= TOL_IN && errF <= tolHighNow;
        boolean outBand = Math.abs(err) > TOL_OUT || errF > tolHighNow + (TOL_OUT - TOL_IN);
        if (target <= 0) { gateOpen = false; inTolSince = -1; }
        else if (gateOpen) { if (outBand) { gateOpen = false; inTolSince = -1; } }
        else if (inBand)
        {
            if (inTolSince < 0) inTolSince = now;
            if (now - inTolSince >= SETTLE_S) gateOpen = true;
        }
        else inTolSince = -1;

        // 5. Shot counter (log only), relative to the wheel's own speed between balls
        countShots(now);

        // 6. Feeder (+ intake): hand control first, then the gated automatic fire with anti-pinch
        boolean allowed = autoFeed && (gateOpen || forceFeed);
        if (allowed) commitUntil = now + FEED_COMMIT_S;
        boolean autoRun = autoFeed && (allowed || now < commitUntil);
        double scale = target > 0 ? feedScaleSetting : 1.0;   // slower feed while firing, full power to clear
        feedScaleNow = scale;
        if (manualFeed) feedPower = FEED_POWER * scale;
        else if (manualReverse) feedPower = -FEED_POWER;
        else if (autoRun) feedPower = FEED_POWER * scale;
        else feedPower = 0;
        feeder.setPower(feedPower);

        // 7. Volley: starts with a forward feed while the wheel spins, ends BOOST_HOLD_S after the feed stops.
        //    Logged: speed at the start, lowest speed, drop in % (one ball on the bench: about 5 %).
        boolean feedingFwd = target > 0 && feedPower * FEED_POWER > 0;
        if (feedingFwd)
        {
            if (!inVolley) { inVolley = true; volleyStartRpm = rpm; volleyMinRpm = rpm; volleyTarget = target; volleyDistance = lastDistance; }
            volleyUntil = now + BOOST_HOLD_S;
        }
        if (inVolley)
        {
            volleyMinRpm = Math.min(volleyMinRpm, rpm);
            if (now >= volleyUntil || target <= 0)
            {
                inVolley = false;
                volleys++;
                double dropPct = 100.0 * (volleyStartRpm - volleyMinRpm) / Math.max(volleyTarget, 1);
                log.log("Mech/Shooter/VolleyDropPct", dropPct);
                log.event("Mech", String.format(Locale.ROOT, "Shooter : volee %d, distance %.2f m, cible %.0f (corr %+.0f), depart %.0f, min %.0f (-%.1f %%)%s",
                        volleys, volleyDistance, volleyTarget, trim, volleyStartRpm, volleyMinRpm, dropPct,
                        (boostEnabled ? ", boost ON" : ", boost OFF") + String.format(Locale.ROOT, ", feeder x%.1f", feedScaleSetting)));
                lastVolleyDrop = dropPct;
            }
        }
        linkIntake = intakeFor(feedPower);
        linkTime = now;

        log.log("Mech/Shooter/Alliance", BiobuzzField.alliance().name());
        log.log("Mech/Shooter/TargetCell", rearCell ? "FOND" : "PUBLIC");
        log.log("Mech/Shooter/CellX", cellX);
        log.log("Mech/Shooter/CellY", cellY);
        log.log("Mech/Shooter/DistanceM", distance);
        log.log("Mech/Shooter/AimErrDeg", aimErrDeg);
        log.log("Mech/Shooter/PoseOk", poseOk);
        log.log("Mech/Shooter/TrimRpm", trim);
        log.log("Mech/Shooter/TargetRpm", target);
        log.log("Mech/Shooter/Rpm", rpm);
        log.log("Mech/Shooter/ErrPct", err * 100.0);
        log.log("Mech/Shooter/RpmFiltered", rpmFiltered);
        log.log("Mech/Shooter/TolHighPct", tolHighNow * 100.0);
        log.log("Mech/Shooter/Ready", gateOpen);
        log.log("Mech/Shooter/AutoFeed", autoFeed);
        log.log("Mech/Shooter/Feeder", feedPower);
        log.log("Mech/Shooter/IntakeCmd", linkIntake);
        log.log("Mech/Shooter/Shots", shots);
        log.log("Mech/Shooter/kF", kF);
        log.log("Mech/Shooter/BatteryV", volts);
        log.log("Mech/Shooter/Boost", boosting);
        log.log("Mech/Shooter/OwnControl", ownControl);
        log.log("Mech/Shooter/InVolley", inVolley);
        log.log("Mech/Shooter/FeedScale", scale);
        log.log("Mech/Shooter/BoostEnabled", boostEnabled);
    }

    private void countShots(double now)
    {
        double dt = lastPeriodic < 0 ? 0 : Math.min(0.1, now - lastPeriodic);
        lastPeriodic = now;
        if (target <= 0 || Math.abs(target - countTarget) > 0.02 * Math.max(countTarget, 1))
        {   // stopped, or a real target change: wait to be at speed again
            countTarget = target; baseRpm = 0; dipArmed = false; rearmSince = -1;
            if (target <= 0) return;
        }
        double band = REARM_FRAC * DIP * baseRpm;
        if (baseRpm <= 0) { if (gateOpen && Math.abs(rpm - target) <= TOL_IN * target) { baseRpm = rpm; dipArmed = true; } }
        else if (dipArmed)
        {
            if (rpm >= baseRpm - band) baseRpm += (rpm - baseRpm) * Math.min(1, dt / BASE_TAU_S);   // frozen in a drop
            if (rpm < baseRpm * (1 - DIP)) { shots++; dipArmed = false; rearmSince = -1; }
        }
        else if (rpm >= baseRpm - band)
        {
            if (rearmSince < 0) rearmSince = now;
            if (now - rearmSince >= REARM_S) dipArmed = true;
        }
        else rearmSince = -1;
    }

    /** Wheel free: no closed loop, no braking. */
    private void coast()
    {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        velocityMode = false;
        ownControl = false;
        ownPower = Double.NaN;
        sentTicks = Double.NaN;
    }

    private static double wrap(double a)
    {
        double r = Math.IEEEremainder(a, 2 * Math.PI);
        return r <= -Math.PI ? r + 2 * Math.PI : r;
    }

    /** Wheel at speed: feeding is allowed. */
    public boolean ready() { return gateOpen; }

    /** Balls counted since init (wheel speed drops). */
    public int shots() { return shots; }

    @Override public void stop() { feeder.setPower(0); linkIntake = 0; linkTime = -1; feedScaleNow = 1.0; coast(); }

    private static String colour() { return BiobuzzField.alliance() == BiobuzzField.Alliance.RED ? "ROUGE" : "BLEU"; }

    @Override
    public String status()
    {
        String where;
        if (poseOk)
        {
            double lo = DISTANCE_TABLE[0][0] - TABLE_MARGIN_M, hi = DISTANCE_TABLE[DISTANCE_TABLE.length - 1][0] + TABLE_MARGIN_M;
            where = String.format(Locale.ROOT, "%s cellule %s | %.2f m%s", colour(), rearCell ? "FOND" : "PUBLIC",
                    distance, distance < lo || distance > hi ? " HORS TABLE" : "");
        }
        else where = colour() + " | POSE ABSENTE"
                + (Double.isNaN(lastDistance) ? " (milieu de table)" : String.format(Locale.ROOT, " (garde %.2f m)", lastDistance));
        String state = target <= 0 ? "arret" : gateOpen ? "PRET" : "monte";
        String aim = "";
        if (!Double.isNaN(aimErrDeg))
            aim = Math.abs(aimErrDeg) < AIM_OK_DEG ? " | vise OK"
                    : String.format(Locale.ROOT, " | vise : tourne %.0f deg a %s", Math.abs(aimErrDeg), aimErrDeg > 0 ? "gauche" : "droite");
        return String.format(Locale.ROOT, "Shooter %s | %s %.0f/%.0f tr/min%s%s | %.2f V",
                where, state, rpm, target, trim != 0 ? String.format(Locale.ROOT, " (corr %+.0f)", trim) : "",
                keepSpinning ? " [maintien]" : "", volts) + aim
                + String.format(Locale.ROOT, "\nBoost %s | feeder x%.1f | volee %d%s", boostEnabled ? "ON" : "OFF", feedScaleSetting, volleys,
                        Double.isNaN(lastVolleyDrop) ? "" : String.format(Locale.ROOT, " : chute %.1f %%", lastVolleyDrop));
    }
}
