package org.firstinspires.ftc.teamcode.mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.NamedActions;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Flywheel shooter + feeder, V6 (drop-in replacement of the V5 conversion: same hardware names, directions and
 * existing buttons).
 *
 * <h2>What changes from V5</h2>
 * <ol>
 *   <li><b>Gated automatic fire.</b> The feeder only pushes a ball when the flywheel is at speed. Two thresholds
 *       (hysteresis): fire may START only when the error is below {@link #TOL_IN} for {@link #SETTLE_S}; once
 *       firing, the feeder keeps running until the error exceeds {@link #TOL_OUT}. A small dip caused by one ball
 *       does not stop the volley; a big dip pauses the feeder until the wheel has recovered.</li>
 *   <li><b>Shooting presets.</b> Three target speeds (near / middle / far), one button each, instead of tuning the
 *       speed with +/-50 RPM during the match. D-pad right/left still adjusts (the CURRENT preset).</li>
 *   <li><b>True free spin-down.</b> In RUN_USING_ENCODER, setPower(0) asks the hub for a ZERO VELOCITY (closed loop),
 *       which brakes the wheel with the motor. V6 switches to RUN_WITHOUT_ENCODER + FLOAT when the wheel is off.</li>
 *   <li><b>Optional "keep spinning" toggle</b>: the wheel stays at speed between volleys (no spin-up wait).</li>
 *   <li><b>Shot counter</b> from the speed dips (each dip deeper than {@link #DIP} counts as one ball).</li>
 *   <li><b>Anti-blocking</b> (V6.2): the feeder finishes pushing a ball for {@link #FEED_COMMIT_S} after the gate
 *       closes; a forward push if the wheel does not recover within {@link #STALL_S}; a short reverse if the feeder
 *       runs {@link #JAM_S} without any shot (both OFF while {@link #ANTI_JAM} is false). Feeder in
 *       RUN_WITHOUT_ENCODER + FLOAT.</li>
 * </ol>
 *
 * <h2>Buttons</h2>
 * Driver (gamepad 1):
 * <ul>
 *   <li>L2 held = AUTO FIRE: wheel at the preset speed, feeder AND intake run only when at speed (recommended in
 *       match). No need to hold L1.</li>
 *   <li>R2 held = wheel at the preset speed, no automatic feed (unchanged).</li>
 *   <li>D-pad up = MANUAL feed; D-pad down = feeder reverse. The intake always follows the feeder.</li>
 *   <li>Cross (a) / Circle (b) / Square (x) = preset NEAR / MIDDLE / FAR.</li>
 *   <li>Triangle (y) = toggle "keep spinning" (wheel stays at the preset speed even when nothing is held).</li>
 *   <li>D-pad right / left (one press) = current preset +50 / -50 RPM.</li>
 * </ul>
 * Tuning (gamepad 2): D-pad up / down = kP +/- 1, D-pad right / left = feedforward x +/- 1 %, bumpers right / left =
 * kI +/- 0.5 (sent to the hub). kF is computed (speed and battery compensated feedforward, see FF_KV).
 *
 * <h2>Speeds</h2>
 * RPM values are MOTOR RPM (28 ticks per revolution of the bare motor), as in V5. ticks/s = RPM * 28 / 60.
 *
 * <h2>Autonomous named commands</h2>
 * "Tir": spin up, gated feed for {@link #FEED_S} once at speed (forced feed if not at speed after
 * {@link #SPINUP_MAX_S}), then stop. "ShooterOn" / "ShooterOff": start / stop the wheel only.
 *
 * <p>[H] = value to measure / confirm on the robot (see the test protocol).</p>
 */
public final class Shooter implements Mechanism
{
    public static final String MOTOR = "shooterMotor", FEEDER = "feederMotor";
    public static final double TICKS_PER_REV = 28;

    /** Fire may start only when |error| / target stays below this for SETTLE_S. At least 2 hub steps (2 x 42.9 RPM).
     *  [H] */
    public static final double TOL_IN = 0.03;
    /** While firing, the feeder stops when |error| / target goes above this. [H] */
    public static final double TOL_OUT = 0.05;
    /** Time the speed must stay inside TOL_IN before fire is allowed (s). [H] */
    public static final double SETTLE_S = 0.08;
    /** A drop deeper than this fraction of the wheel's speed between balls counts as one ball fired. [H] */
    public static final double DIP = 0.035;   // drops of 132-181 RPM at 3000 (bench 122600)
    /** Feeder power that pushes balls into the wheel (same sign as "feed" in Shooter_V5). */
    public static final double FEED_POWER = -1.0;
    /** Intake power while the feeder pushes balls to the wheel (intake FORWARD). The intake is needed to bring the
     *  balls to the feeder; -1 is the direction checked on the robot (calibration of 2026-12-05). The intake follows
     *  the feeder ({@link #intakeFor}): same direction, stopped when the feeder is stopped; it stops (does not
     *  reverse) during the automatic unjam. */
    public static final double INTAKE_FEED_POWER = -1.0;

    /** Intake command matching a feeder command: feeding -> INTAKE_FEED_POWER, reverse -> its opposite, 0 -> 0. */
    public static double intakeFor(double feederPower) { return feederPower * (INTAKE_FEED_POWER / FEED_POWER); }

    /** Link to the Intake mechanism (no wiring needed in Mechanisms.java): the last intake command of the shooter and
     *  the time it was written. The Intake ignores it when older than {@link #LINK_MAX_AGE_S} (shooter disabled or in
     *  error: the intake must not keep running). Reset in init and stop (statics survive between OpModes). */
    static final double LINK_MAX_AGE_S = 0.25;
    private static volatile double linkIntake = 0, linkTime = -1;

    /** Intake command requested by the shooter at time {@code now}, 0 if none or too old. */
    static double intakeRequest(double now)
    {
        double t = linkTime;
        return t >= 0 && now - t >= 0 && now - t <= LINK_MAX_AGE_S ? linkIntake : 0;
    }
    /** Autonomous "Tir": max wait for the wheel, then feed duration (s). [H] */
    public static final double SPINUP_MAX_S = 2.0, FEED_S = 1.5;
    /** Max motor RPM accepted as a target. */
    public static final double MAX_RPM = 6000;
    /** Anti-pinch: once the gate has let a ball go, the feeder keeps pushing this long after the gate closes, so the
     *  ball is not left half-engaged between the stopped feeder and the spinning wheel (s). [H] slow-motion video. */
    public static final double FEED_COMMIT_S = 0.12;
    /** Stuck ball at the wheel: if the gate stays closed this long while firing, give a forward push of
     *  FEED_COMMIT_S (s). Must stay above the normal recovery time. [H] */
    public static final double STALL_S = 0.7;
    /** Upstream jam: feeder running this long without any shot detected -> short reverse of UNJAM_S (s). Must stay
     *  ABOVE the normal wait for the next ball: 2.0 to 2.8 s between balls on the bench of 05/12 (122600); 0.8 s
     *  reversed the feeder (and the intake) while the next ball was simply on its way. [H] */
    public static final double JAM_S = 3.0, UNJAM_S = 0.2;
    /** ANTI-JAM switch (05/12, test with balls placed one by one): false = no forward push (STALL_S) and no automatic
     *  reverse (JAM_S): the feeder and the intake only run forward while the gate is open (+ FEED_COMMIT_S anti-pinch),
     *  or as the driver commands (D-pad up / down). true = both come back, unchanged. */
    public static final boolean ANTI_JAM = false;

    private static final String[] PRESET_NAMES = {"PRES", "MOYEN", "LOIN"};
    /** Motor RPM of each preset. [H] to be found on the field tomorrow. */
    private final double[] presetRpm = {2600, 3000, 3400};
    private int preset = 1;

    private DcMotorEx motor;
    private DcMotor feeder;
    private RealtimeLogger log;

    // Feedforward model, fitted on the bench of 05/12/2026 (WPILOG 122600, battery 13.48 V): the hub output needed to
    // hold v ticks/s is  u = FF_KV * v + FF_KS  (hub units, 32767 = full power). Points: P 22.9 F 13.43 -> 1361 ticks/s,
    // P 33 F 21 -> 1606 ticks/s; the full-power test (2440 ticks/s) falls within 1 % of the line. FF_KS is the friction.
    // The hub does NOT compensate the battery, so the code does: kF = (FF_KV + FF_KS / v) * FF_VREF / V_battery,
    // recomputed when the target changes or the battery moves by more than FF_RESEND_FRAC. Result: no steady error at
    // any speed and any battery, without the I term (I = P/10 overshot 27 % for 2 s on the same bench: wind-up).
    public static final double FF_KV = 11.87, FF_KS = 3549, FF_VREF = 13.48;
    private static final double FF_RESEND_FRAC = 0.01, FF_CHECK_S = 0.2;
    private double kP = 23, kI = 0, kF = 14.4;   // kF: computed in periodic (value shown = last sent)
    private double ffScale = 1.0;                // manual trim of the feedforward (gamepad 2), 1 = model
    private static final double kD = 0.0;
    private VoltageCompensator battery;
    private double volts = FF_VREF, ffCheckAt = -1, kFSentTicks = Double.NaN, kFSentVolts = Double.NaN;

    // Commands (set by teleop() or by the autonomous actions)
    private boolean spin = false;          // wheel at the preset speed
    private boolean keepSpinning = false;  // driver toggle
    private boolean autoFeed = false;      // feed automatically when at speed
    private boolean forceFeed = false;     // autonomous: feed even if not at speed (timeout)
    private boolean manualFeed = false, manualReverse = false;

    // State
    private boolean velocityMode = false;  // motor currently in RUN_USING_ENCODER
    private double sentTicks = Double.NaN; // last velocity sent to the hub
    private double rpm = 0;
    private boolean gateOpen = false;      // feeding allowed
    private double inTolSince = -1;
    private boolean dipArmed = false;
    private double baseRpm = 0, lastPeriodic = -1, countTarget = 0;   // wheel speed between balls (slow average), for the shot counter
    /** Shot counter: time constant of the between-balls speed average (s); after a dip, re-armed once the speed has
     *  stayed within REARM_FRAC x DIP of that average for REARM_S. Replayed on WPILOG 122600: 14 balls, 14 counts,
     *  no false count at rest (a 45 RPM band missed balls: the hub measures in steps of 42.9 RPM). */
    private static final double BASE_TAU_S = 0.3, REARM_FRAC = 0.75, REARM_S = 0.1;
    private double rearmSince = -1;
    private int shots = 0;
    private double feedPower = 0;
    private double commitUntil = -1, gateClosedSince = -1, runSince = -1, unjamUntil = -1;
    private int jams = 0, pushes = 0;
    private boolean volleyStarted = false;

    private final EdgeDetector up1 = new EdgeDetector(), down1 = new EdgeDetector();
    private final EdgeDetector aBtn = new EdgeDetector(), bBtn = new EdgeDetector(), xBtn = new EdgeDetector(), yBtn = new EdgeDetector();
    private final EdgeDetector p2Up = new EdgeDetector(), p2Down = new EdgeDetector(), f2Up = new EdgeDetector(), f2Down = new EdgeDetector();
    private final EdgeDetector i2Up = new EdgeDetector(), i2Down = new EdgeDetector();

    @Override public String name() { return "Shooter"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        linkIntake = 0; linkTime = -1;   // nothing left from a previous OpMode
        this.log = log;
        battery = new VoltageCompensator(hw, 12.0, 0.1, 0.2);   // 10 Hz, filtered (sag at spin-up)
        volts = battery.getVoltage();
        motor = hw.get(DcMotorEx.class, MOTOR);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        coast();
        feeder = hw.get(DcMotor.class, FEEDER);
        feeder.setDirection(DcMotor.Direction.REVERSE);
        feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);           // plain power, never a velocity loop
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
                    else if (now - t0 > SPINUP_MAX_S) { tFeed = now; autoFeed = true; forceFeed = true; } // give up waiting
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

    private void applyPidf() { motor.setVelocityPIDFCoefficients(kP, kI, kD, kF); }

    /** Wheel free: no closed loop, no braking. */
    private void coast()
    {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        velocityMode = false;
        sentTicks = Double.NaN;
    }

    private double targetRpm() { return !spin ? 0 : !Double.isNaN(externalRpm) ? externalRpm : presetRpm[preset]; }

    /** Feedforward gain for a target (ticks/s) at a battery voltage (V), hub units. */
    public static double feedforwardF(double ticks, double volts)
    {
        double v = volts > 6 ? volts : FF_VREF;   // bad read -> model voltage
        return (FF_KV + FF_KS / Math.max(ticks, 100)) * FF_VREF / v;
    }

    // ------------------------------------------------------------------ external control (calibration benches)
    private double externalRpm = Double.NaN;

    /** Drives the shooter without teleop() (benches): wheel at {@code rpmTarget} when {@code spinOn}, automatic gated
     *  fire (feeder + intake) while {@code fire}. Call every loop BEFORE periodic(); do not call teleop(). */
    public void command(double rpmTarget, boolean spinOn, boolean fire)
    {
        externalRpm = Math.max(0, Math.min(MAX_RPM, rpmTarget));
        spin = spinOn || fire;
        autoFeed = fire;
        forceFeed = false;
        manualFeed = false;
        manualReverse = false;
    }

    public double rpm() { return rpm; }
    public int shots() { return shots; }
    public double feedforwardScale() { return ffScale; }
    public double batteryVolts() { return volts; }

    /** Wheel at speed: feeding is allowed (same gate as the automatic fire). */
    public boolean ready() { return gateOpen; }

    @Override
    public void teleop(Gamepad driver, Gamepad operator)
    {
        if (yBtn.rising(driver.y)) { keepSpinning = !keepSpinning; log.event("Mech", "Shooter : maintien " + (keepSpinning ? "ON" : "OFF")); }
        boolean fire = driver.left_trigger > 0.5;
        spin = fire || driver.right_trigger > 0.5 || keepSpinning;
        autoFeed = fire;
        forceFeed = false;
        manualFeed = driver.dpad_up;
        manualReverse = !manualFeed && driver.dpad_down;

        int before = preset;
        if (aBtn.rising(driver.a)) preset = 0;
        if (bBtn.rising(driver.b)) preset = 1;
        if (xBtn.rising(driver.x)) preset = 2;
        if (preset != before) log.event("Mech", "Shooter : preset " + PRESET_NAMES[preset]);
        if (up1.rising(driver.dpad_right)) presetRpm[preset] += 50;
        if (down1.rising(driver.dpad_left)) presetRpm[preset] -= 50;
        presetRpm[preset] = Math.max(0, Math.min(MAX_RPM, presetRpm[preset]));

        boolean changed = false;
        if (p2Up.rising(operator.dpad_up)) { kP += 1; changed = true; }
        if (p2Down.rising(operator.dpad_down)) { kP = Math.max(0, kP - 1); changed = true; }
        if (f2Up.rising(operator.dpad_right)) { ffScale += 0.01; changed = true; }
        if (f2Down.rising(operator.dpad_left)) { ffScale = Math.max(0.5, ffScale - 0.01); changed = true; }
        if (i2Up.rising(operator.right_bumper)) { kI += 0.5; changed = true; }
        if (i2Down.rising(operator.left_bumper)) { kI = Math.max(0, kI - 0.5); changed = true; }
        if (changed)
        {
            kFSentTicks = Double.NaN;   // periodic() recomputes kF and sends the PIDF
            log.event("Mech", String.format(Locale.ROOT, "Shooter PIDF kP=%.1f kI=%.1f FF x%.2f", kP, kI, ffScale));
        }
    }

    @Override
    public void periodic(double now)
    {
        double target = targetRpm();

        // 1. Wheel command
        if (target > 0)
        {
            if (!velocityMode)
            {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                kFSentTicks = Double.NaN;   // PIDF sent just below, with the feedforward of this target
                velocityMode = true;
            }
            double ticks = target * TICKS_PER_REV / 60.0;
            // feedforward: new target, gain change, or battery moved by more than 1 % (checked at 5 Hz)
            if (now >= ffCheckAt) { volts = battery.getVoltage(); ffCheckAt = now + FF_CHECK_S; }
            if (ticks != kFSentTicks || Double.isNaN(kFSentVolts) || Math.abs(volts - kFSentVolts) > FF_RESEND_FRAC * kFSentVolts)
            {
                kF = ffScale * feedforwardF(ticks, volts);
                applyPidf();
                kFSentTicks = ticks;
                kFSentVolts = volts;
            }
            if (ticks != sentTicks) { motor.setVelocity(ticks); sentTicks = ticks; }
        }
        else if (velocityMode) coast();

        // 2. Measurement
        rpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
        double err = target > 0 ? (rpm - target) / target : 0;   // > 0 = too fast

        // 3. Fire gate (hysteresis)
        if (target <= 0) { gateOpen = false; inTolSince = -1; }
        else if (gateOpen) { if (Math.abs(err) > TOL_OUT) { gateOpen = false; inTolSince = -1; } }
        else if (Math.abs(err) <= TOL_IN)
        {
            if (inTolSince < 0) inTolSince = now;
            if (now - inTolSince >= SETTLE_S) gateOpen = true;
        }
        else inTolSince = -1;

        // 4. Shot counter, relative to the wheel's OWN speed between balls (not to the target): a wheel sitting a little
        //    above or below its target still counts every ball. A drop of DIP below that speed = one ball; re-armed
        //    once back near it for REARM_S. The average is frozen during a dip.
        double dt = lastPeriodic < 0 ? 0 : Math.min(0.1, now - lastPeriodic);
        lastPeriodic = now;
        double band = REARM_FRAC * DIP * baseRpm;
        if (target != countTarget) { countTarget = target; baseRpm = 0; dipArmed = false; }   // new target: wait to be at speed
        if (target <= 0) { dipArmed = false; baseRpm = 0; }
        else if (baseRpm <= 0) { if (gateOpen) { baseRpm = rpm; dipArmed = true; } }        // first time at speed
        else if (dipArmed)
        {
            if (rpm >= baseRpm - band) baseRpm += (rpm - baseRpm) * Math.min(1, dt / BASE_TAU_S);   // frozen in a descent
            if (rpm < baseRpm * (1 - DIP)) { shots++; dipArmed = false; rearmSince = -1; runSince = now; }   // a ball
        }
        else if (rpm >= baseRpm - band)
        {
            if (rearmSince < 0) rearmSince = now;
            if (now - rearmSince >= REARM_S) dipArmed = true;
        }
        else rearmSince = -1;

        // 5. Feeder: manual override first, then the automatic fire
        boolean allowed = autoFeed && (gateOpen || forceFeed);
        if (allowed) { commitUntil = now + FEED_COMMIT_S; volleyStarted = true; }   // anti-pinch: finish pushing the ball
        if (!autoFeed) volleyStarted = false;
        if (ANTI_JAM && autoFeed && !allowed && volleyStarted)              // never during the first spin-up
        {
            if (gateClosedSince < 0) gateClosedSince = now;
            if (now - gateClosedSince > STALL_S)                            // wheel not recovering: stuck ball?
            { commitUntil = now + FEED_COMMIT_S; gateClosedSince = now; pushes++; log.event("Mech", "Shooter : poussee anti-blocage"); }
        }
        else gateClosedSince = -1;
        boolean autoRun = autoFeed && (allowed || now < commitUntil);
        if (autoRun) { if (runSince < 0) runSince = now; } else runSince = -1;
        if (ANTI_JAM && autoRun && now - runSince > JAM_S)                  // feeding, no shot: upstream jam
        { unjamUntil = now + UNJAM_S; runSince = -1; jams++; log.event("Mech", "Shooter : degagement (marche arriere)"); }

        if (manualFeed) feedPower = FEED_POWER;
        else if (manualReverse) feedPower = -FEED_POWER;
        else if (autoFeed && now < unjamUntil) feedPower = -FEED_POWER;
        else if (autoRun) feedPower = FEED_POWER;
        else feedPower = 0;
        feeder.setPower(feedPower);
        // Intake = feeder, except during the AUTOMATIC unjam: the intake stops (reversing it would pull the next balls
        // back and push the hopper against the feeder). D-pad down (driver's choice) still reverses both.
        boolean autoUnjam = !manualFeed && !manualReverse && autoFeed && now < unjamUntil;
        linkIntake = autoUnjam ? 0 : intakeFor(feedPower);
        linkTime = now;

        log.log("Mech/Shooter/TargetRpm", target);
        log.log("Mech/Shooter/Rpm", rpm);
        log.log("Mech/Shooter/ErrPct", err * 100.0);
        log.log("Mech/Shooter/Ready", gateOpen);
        log.log("Mech/Shooter/AutoFeed", autoFeed);
        log.log("Mech/Shooter/Feeder", feedPower);
        log.log("Mech/Shooter/IntakeCmd", linkIntake);
        log.log("Mech/Shooter/Shots", shots);
        log.log("Mech/Shooter/BaseRpm", baseRpm);
        log.log("Mech/Shooter/Jams", jams);
        log.log("Mech/Shooter/StallPushes", pushes);
        log.log("Mech/Shooter/Preset", preset);
        log.log("Mech/Shooter/kP", kP);
        log.log("Mech/Shooter/kI", kI);
        log.log("Mech/Shooter/kF", kF);
        log.log("Mech/Shooter/FFScale", ffScale);
        log.log("Mech/Shooter/BatteryV", volts);
    }

    @Override public void stop() { feeder.setPower(0); linkIntake = 0; linkTime = -1; coast(); }

    @Override
    public String status()
    {
        String state = !spin ? "arret" : gateOpen ? "PRET" : "monte";
        return String.format(Locale.ROOT, "Shooter %s %s %.0f/%.0f tr/min%s  tirs %d  antiblocage %s  kP %.1f kI %.1f kF %.2f (FF x%.2f, %.2f V)",
                PRESET_NAMES[preset], state, rpm, presetRpm[preset], keepSpinning ? " [maintien]" : "", shots, ANTI_JAM ? pushes + "/" + jams : "OFF", kP, kI, kF, ffScale, volts);
    }
}
