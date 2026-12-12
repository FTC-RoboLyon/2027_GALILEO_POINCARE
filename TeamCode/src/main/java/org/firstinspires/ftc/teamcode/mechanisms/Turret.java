package org.firstinspires.ftc.teamcode.mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Turret, converted from the team's {@code mecanism/Turret}. For now it only MEASURES its orientation (it is not
 * driven): degrees = encoder ticks / (28 * gear ratio / 360).
 *
 * <p>Fixes from the original: (1) the encoder is reset THEN put in RUN_USING_ENCODER (the original order left the
 * motor in STOP_AND_RESET_ENCODER, where it cannot turn once driven); (2) the orientation is computed every loop
 * (the original loop() was never called by Complete_V1, so it always displayed 0). The zero is the position at INIT.</p>
 */
public final class Turret implements Mechanism
{
    public static final String MOTOR = "Turret";
    public static final double TICKS_PER_REV = 28, GEAR_RATIO = 20;
    private static final double TICKS_PER_DEG = TICKS_PER_REV * GEAR_RATIO / 360.0;

    private DcMotorEx motor;
    private RealtimeLogger log;
    private double deg = 0;

    @Override public String name() { return "Turret"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        motor = hw.get(DcMotorEx.class, MOTOR);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void periodic(double now)
    {
        deg = motor.getCurrentPosition() / TICKS_PER_DEG;
        log.log("Mech/Turret/OrientationDeg", deg);
    }

    @Override public void stop() { motor.setPower(0); }

    public double getOrientationDeg() { return deg; }

    @Override public String status() { return String.format(Locale.ROOT, "Tourelle %.1f deg", deg); }
}
