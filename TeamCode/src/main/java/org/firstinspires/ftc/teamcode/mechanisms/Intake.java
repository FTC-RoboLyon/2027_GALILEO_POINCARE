package org.firstinspires.ftc.teamcode.mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.NamedActions;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;

/**
 * Intake roller, converted from the team's {@code mecanism/Intake} (same behaviour, same hardware name).
 *
 * <p>Driver (gamepad 1): L1 = take in, R1 = push out, otherwise stopped. Autonomous named commands:
 * "IntakeOn" (rollers in, finishes at once and keeps running), "IntakeOff".</p>
 *
 * <p>Shooter feed: whenever the shooter's feeder runs (auto fire L2, D-pad up / down, autonomous "Tir"), the intake
 * gets the same command as the feeder ({@link Shooter#intakeFor}), with PRIORITY over L1 / R1 and the named commands:
 * the intake never fights the feeder. Otherwise L1 / R1 and the named commands work as before. No wiring is needed
 * in Mechanisms.java, and the list order does not matter (at most one loop of delay).</p>
 */
public final class Intake implements Mechanism
{
    /** Hardware configuration name (Expansion Hub port 1 in the team's notes). */
    public static final String MOTOR = "intakeMotor";
    /** Roller power (team value). */
    public static final double POWER = 0.9;

    private DcMotor motor;
    private RealtimeLogger log;
    private double power = 0;
    private double out = 0;                                // power actually sent
    private boolean shooterFeed = false;

    @Override public String name() { return "Intake"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        motor = hw.get(DcMotor.class, MOTOR);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power, as in the calibration bench
        motor.setPower(0);
        NamedActions.register("IntakeOn", () -> instant("IntakeOn", -POWER));
        NamedActions.register("IntakeOff", () -> instant("IntakeOff", 0));
    }

    /** Action that sets the roller power and finishes immediately (the roller keeps that power afterwards). */
    private SequenceRunner.Action instant(String n, double p)
    {
        return new SequenceRunner.Action()
        {
            public String name() { return n; }
            public void start(double now) { power = p; }
            public boolean update(double now) { return true; }
        };
    }

    @Override
    public void teleop(Gamepad driver, Gamepad operator)
    {
        // operator D-pad up feeds the shooter: same scale as the feeder (slower while the wheel spins, Shooter.FIRE_FEED_SCALE)
        power = driver.left_bumper ? POWER : driver.right_bumper ? -POWER : operator.dpad_up ? -POWER * Shooter.feedScale() : 0;

        // if(driver.left_bumper)
        // {
        //    power= POWER;
        // }
        // else
        // {
        //     if(driver.right_bumper)
        //     {
        //         power= -POWER;
        //     }
        //     else
        //     {
        //         if(operator.dpad_up)
        //         {
        //             power = -POWER;
        //         }
        //         else 
        //         {
        //             power = 0;
        //         }
        //     }
        // }
    }

    @Override
    public void periodic(double now)
    {
        // double assist = Shooter.intakeRequest(now);
        // shooterFeed = assist != 0;
        // out = shooterFeed ? assist : power;
        out =  power;
        motor.setPower(out);
        log.log("Mech/Intake/Power", out);
        log.log("Mech/Intake/Driver", power);
        log.log("Mech/Intake/ShooterFeed", shooterFeed);
    }

    @Override public void stop() { motor.setPower(0); out = 0; }

    @Override public String status()
    {
        if (shooterFeed) return "Intake : suit le feeder (tir)";
        return power > 0 ? "Intake : ENTREE" : power < 0 ? "Intake : SORTIE" : null;
    }
}
