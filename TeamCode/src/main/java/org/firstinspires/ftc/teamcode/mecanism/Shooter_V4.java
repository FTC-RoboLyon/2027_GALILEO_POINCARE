package org.firstinspires.ftc.teamcode.mecanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter_V4 {

    private DcMotorEx shooterMotorFront;
    private Servo releaseServo;

    private final double kP = 30;
    private final double kI = 0.0;
    private final double kD = 0.0;
    private final double kF = 15;
    private static final double ticksPerRevolution = 28;
    private double targetRPM = 2000;
    private final double servoReleasePos = 0.9;  // peut etre entre 0 et 1 je crois a verifier
    private boolean _isRelease = false;

    public void init(HardwareMap hwMap) {
        shooterMotorFront = hwMap.get(DcMotorEx.class, "shooterMotorFront");
        shooterMotorFront.setDirection(DcMotorEx.Direction.REVERSE);
//        shooterMotorFront.setPower(0);

        shooterMotorFront.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotorFront.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        releaseServo = hwMap.get(Servo.class, "releaseServo");
        releaseServo.setPosition(0.9);
    }

    private double targetRpmToTargetTicksPerSecond() {
        return targetRPM * (ticksPerRevolution / 60);
    }

    public void adjust_shootPower(boolean increase, boolean decrease) {
        if (increase) {
            targetRPM = targetRPM + 50;
        }
        if (decrease) {
            targetRPM = targetRPM - 50;
        }
    }

    public void shoot(boolean forward) {
        double targetTicksPerSecond = targetRpmToTargetTicksPerSecond();
        if (forward) {
            shooterMotorFront.setVelocity(targetTicksPerSecond);
        } else {
//            shooterMotorFront.setPower(0);
            shooterMotorFront.setVelocity(0);
        }
    }
    public void release(boolean isRelease){
        if (isRelease){
            releaseServo.setPosition(servoReleasePos);
            _isRelease = true;
        }
        else {
            releaseServo.setPosition(0.1);
            _isRelease = false;
        }
    }

    public double getRPMFront() {return (shooterMotorFront.getVelocity() * 60) / ticksPerRevolution / 2;}
    public double getTargetRPM() {return targetRPM;}
    public double servoPos() {return releaseServo.getPosition();}
    public boolean isReleased() {return _isRelease;}

}
