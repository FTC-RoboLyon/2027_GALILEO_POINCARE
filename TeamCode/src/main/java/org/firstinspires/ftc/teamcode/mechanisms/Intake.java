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

    @Override public String name() { return "Intake"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        motor = hw.get(DcMotor.class, MOTOR);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setPower(0);
        NamedActions.register("IntakeOn", () -> instant("IntakeOn", POWER));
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
        power = driver.left_bumper ? POWER : driver.right_bumper ? -POWER : 0;
    }

    @Override
    public void periodic(double now)
    {
        motor.setPower(power);
        log.log("Mech/Intake/Power", power);
    }

    @Override public void stop() { motor.setPower(0); }

    @Override public String status() { return power > 0 ? "Intake : ENTREE" : power < 0 ? "Intake : SORTIE" : null; }
}
