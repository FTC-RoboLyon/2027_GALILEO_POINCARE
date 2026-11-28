package org.firstinspires.ftc.teamcode.mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.NamedActions;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Flywheel shooter + feeder, converted from the team's {@code mecanism/Shooter_V5} (the version used by Complete_V1):
 * same hardware names, directions, gains and buttons.
 *
 * <h2>Control</h2>
 * The flywheel speed is closed by the REV hub itself (RUN_USING_ENCODER + setVelocity), with the PIDF coefficients
 * below. Speed conversion: ticks/s = RPM * 28 / 60 (28 ticks per revolution of the bare motor).
 *
 * <h2>Buttons (as in Complete_V1)</h2>
 * Driver (gamepad 1): R2 held = flywheel at the target speed (released = power 0, free spin-down); D-pad up = feed,
 * D-pad down = feeder reverse; D-pad right / left (one press) = target +50 / -50 RPM. Tuning (gamepad 2): D-pad up / down
 * = kP +/- 0.5, D-pad right / left = kF +/- 0.5.
 *
 * <h2>Changes from Shooter_V5 (fixes)</h2>
 * <ul>
 *   <li>kP / kF changed on gamepad 2 are now SENT to the hub (Shooter_V5 changed its fields but never called
 *       setVelocityPIDFCoefficients again, so the tuning had no effect).</li>
 *   <li>Target bounded to [0, 6000] RPM (bare motor no-load speed).</li>
 *   <li>Logged every loop under Mech/Shooter/... (target, measured RPM, kP, kF, feeder, ready).</li>
 * </ul>
 *
 * <h2>Autonomous named command "Tir"</h2>
 * Spins up to the target, waits until the speed is within {@link #READY_TOL} of it (at most {@link #SPINUP_MAX_S}),
 * feeds for {@link #FEED_S}, then stops feeder and flywheel. "ShooterOn" / "ShooterOff" only start / stop the flywheel
 * (pre-spin while driving). [H] durations to be measured on the robot.
 */
public final class Shooter implements Mechanism
{
    public static final String MOTOR = "shooterMotor", FEEDER = "feederMotor";
    public static final double TICKS_PER_REV = 28;
    public static final double READY_TOL = 0.05;     // fraction of the target
    public static final double SPINUP_MAX_S = 2.0, FEED_S = 1.0;

    private DcMotorEx motor;
    private DcMotor feeder;
    private RealtimeLogger log;

    private double kP = 33, kF = 21;                 // team values (Shooter_V5)
    private static final double kI = 0.0, kD = 0.0;
    private double targetRpm = 3000;
    private boolean spin = false;
    private double feedPower = 0;
    private double rpm = 0;

    private final EdgeDetector up1 = new EdgeDetector(), down1 = new EdgeDetector(); // driver D-pad right/left
    private final EdgeDetector p2Up = new EdgeDetector(), p2Down = new EdgeDetector(), f2Up = new EdgeDetector(), f2Down = new EdgeDetector();

    @Override public String name() { return "Shooter"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        motor = hw.get(DcMotorEx.class, MOTOR);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPidf();
        feeder = hw.get(DcMotor.class, FEEDER);
        feeder.setDirection(DcMotor.Direction.REVERSE);
        feeder.setPower(0);

        NamedActions.register("ShooterOn", () -> instant("ShooterOn", true));
        NamedActions.register("ShooterOff", () -> instant("ShooterOff", false));
        NamedActions.register("Tir", () -> new SequenceRunner.Action()
        {
            double t0, tFeed = -1;
            public String name() { return "Tir"; }
            public void start(double now) { spin = true; t0 = now; tFeed = -1; }
            public boolean update(double now)
            {
                if (tFeed < 0 && (ready() || now - t0 > SPINUP_MAX_S)) tFeed = now;   // ready, or give up waiting
                if (tFeed < 0) return false;
                feedPower = -1;                                                     // same sign as "feed" in Shooter_V5
                if (now - tFeed < FEED_S) return false;
                feedPower = 0; spin = false;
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

    /** Flywheel within READY_TOL of a non-zero target. */
    public boolean ready() { return spin && targetRpm > 0 && Math.abs(rpm - targetRpm) <= READY_TOL * targetRpm; }

    @Override
    public void teleop(Gamepad driver, Gamepad operator)
    {
        spin = driver.right_trigger > 0.5;
        feedPower = driver.dpad_up ? -1 : driver.dpad_down ? 1 : 0;   // Shooter_V5.feed(): forward = -1
        if (up1.rising(driver.dpad_right)) targetRpm += 50;
        if (down1.rising(driver.dpad_left)) targetRpm -= 50;
        targetRpm = Math.max(0, Math.min(6000, targetRpm));
        boolean changed = false;
        if (p2Up.rising(operator.dpad_up)) { kP += 0.5; changed = true; }
        if (p2Down.rising(operator.dpad_down)) { kP -= 0.5; changed = true; }
        if (f2Up.rising(operator.dpad_right)) { kF += 0.5; changed = true; }
        if (f2Down.rising(operator.dpad_left)) { kF -= 0.5; changed = true; }
        if (changed) { applyPidf(); log.event("Mech", String.format(Locale.ROOT, "Shooter PIDF kP=%.1f kF=%.1f", kP, kF)); }
    }

    @Override
    public void periodic(double now)
    {
        if (spin) motor.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
        else motor.setPower(0);
        feeder.setPower(feedPower);
        rpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
        log.log("Mech/Shooter/TargetRpm", spin ? targetRpm : 0);
        log.log("Mech/Shooter/Rpm", rpm);
        log.log("Mech/Shooter/Ready", ready());
        log.log("Mech/Shooter/Feeder", feedPower);
        log.log("Mech/Shooter/kP", kP);
        log.log("Mech/Shooter/kF", kF);
    }

    @Override public void stop() { motor.setPower(0); feeder.setPower(0); }

    @Override
    public String status()
    {
        return String.format(Locale.ROOT, "Shooter %s %.0f / %.0f rpm  kP %.1f kF %.1f", spin ? (ready() ? "PRET" : "monte") : "arret",
                rpm, targetRpm, kP, kF);
    }
}
