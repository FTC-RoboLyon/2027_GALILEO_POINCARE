/*******************************************************************************
 *
 * File        : DcMotorWheelIO.java (v1.1)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : FTC WheelIO for one goBILDA motor on a REV hub: open-loop feedforward velocity,
 *               encoder reads (bulk cache), throttled current read.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.LyonLib.FIRST.control.FeedForwardModel;
import org.firstinspires.ftc.LyonLib.FIRST.drive.WheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * FTC implementation of {@link WheelIO} using a {@code DcMotorEx} on a REV
 * Control/Expansion Hub.
 *
 * <p>Open-loop velocity now goes through a {@link FeedForwardModel} (kS + kV)
 * instead of a raw linear mapping: kS overcomes static friction, kV maps a wheel
 * speed (m/s) to a duty cycle. With kS = 0 and kV = 1 / MAX_WHEEL_SPEED_MPS this
 * reduces to the previous behaviour exactly.
 */
public class DcMotorWheelIO implements WheelIO {
    private final DcMotorEx motor;

    // Open-loop wheel feedforward: wheel speed (m/s) -> duty cycle [-1, 1].
    private final FeedForwardModel feedforward;
    // T1 v2: settings read from the immutable RobotConfig snapshot.
    private final RobotConfig cfg;

    private double requestedVoltage;

    // T3b: the current is not part of the hub bulk read [D]: each read is a separate transaction.
    // Read at 4 Hz instead of every loop; the last value is kept in between.
    private static final long CURRENT_PERIOD_NS = 250_000_000L;
    private long lastCurrentReadNs = 0;
    private double lastCurrentAmps = 0.0;

    private String configWarning = null; // C1

    /** C1: hub closed loop only when it is requested AND the motors have encoders. */
    private boolean closedLoop() { return cfg.useClosedLoop && cfg.hasMotorEncoders; }

    /** C1: configuration problem corrected at construction (null if none), for display by the OpMode. */
    public String getConfigWarning() { return configWarning; }

    public DcMotorWheelIO(HardwareMap hardwareMap, String deviceName, boolean reversed, RobotConfig cfg) {
        this.cfg = cfg;
        this.feedforward = new FeedForwardModel(cfg.ffKS, cfg.ffKV, cfg.ffKA);
        // T4: SAFETY. The hub closed loop without an encoder would read 0 speed and go full power (runaway).
        // C1: instead of stopping the OpMode (a TeleOp that refuses to start in a match), that combination is forced
        // back to OPEN loop, which is safe without encoders, and reported through getConfigWarning().
        if (cfg.useClosedLoop && !cfg.hasMotorEncoders)
            configWarning = "drive.useClosedLoop=true sans encodeurs moteurs : BOUCLE OUVERTE forcee (corriger robot.properties)";
        motor = hardwareMap.get(DcMotorEx.class, deviceName);
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(cfg.zeroPowerBrake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // zero the encoder at init
        motor.setMode(closedLoop()
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Output is a duty cycle.
        feedforward.setOutputLimits(-1.0, 1.0);

        requestedVoltage = 0.0;
    }

    @Override
    public void updateInputs(WheelIOInputs inputs) {
        inputs.connected = true; // FTC has no per-motor "connected" flag for now
        if (cfg.hasMotorEncoders)
        {
            inputs.positionMeters = motor.getCurrentPosition()
                    / cfg.wheelTicksPerRev * cfg.wheelCircumference;
            inputs.velocityMetersPerSecond = motor.getVelocity()
                    / cfg.wheelTicksPerRev * cfg.wheelCircumference;
        }
        else
        {
            // T4: no encoder -> no read (saves time). 0 and not NaN: a NaN would propagate into the fusion model
            // and make the pose invalid.
            inputs.positionMeters = 0.0;
            inputs.velocityMetersPerSecond = 0.0;
        }
        long now = System.nanoTime();
        if (now - lastCurrentReadNs >= CURRENT_PERIOD_NS)
        {
            lastCurrentAmps = motor.getCurrent(CurrentUnit.AMPS);
            lastCurrentReadNs = now;
        }
        inputs.statorCurrentAmps = lastCurrentAmps;
        inputs.appliedVolts = requestedVoltage;
        inputs.temperatureCelsius = 0.0; // not exposed by the FTC SDK
    }

    @Override
    public void setVelocity(double metersPerSecond) {
        if (closedLoop()) {
            double ticksPerSecond = metersPerSecond
                    / cfg.wheelCircumference
                    * cfg.wheelTicksPerRev;
            motor.setVelocity(ticksPerSecond);
            // The motor's internal PIDF compensates voltage; log a rough estimate.
            requestedVoltage = metersPerSecond / cfg.maxWheelSpeed
                    * cfg.nominalVoltage;
        } else {
            // kS + kV feedforward, clamped to [-1, 1] by the model's output limits.
            double duty = feedforward.calculate(metersPerSecond);
            motor.setPower(duty);
            requestedVoltage = duty * cfg.nominalVoltage;
        }
    }

    @Override
    public void setVoltage(double volts) {
        // FTC has no direct voltage control; approximate via duty cycle.
        requestedVoltage = UtilsRBL.clamp(-cfg.nominalVoltage,
                volts,
                cfg.nominalVoltage);
        motor.setPower(requestedVoltage / cfg.nominalVoltage);
    }
}
