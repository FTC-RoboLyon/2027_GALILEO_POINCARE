package org.firstinspires.ftc.teamcode.mecanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter_V3 {

    private DcMotorEx shooterMotorFront;
    private DcMotor feederMotorP;
    private DcMotor feederMotorN;
    private Servo shooterServoP;
    private Servo shooterServoN;
    private Servo shooterReleaseServoP;
    private Servo shooterReleaseServoN;

    private final double kP = 30;
    private final double kI = 0.0;
    private final double kD = 0.0;
    private final double kF = 15;
    private static final double ticksPerRevolution = 28;
    private double targetRPM = 2000;
    private final double servoStartPosN = 0.5;  // peut etre entre 0 et 1 je crois a verifier
    private final double servoStartPosP = 0.5;  // peut etre entre 0 et 1 je crois a verifier
    private final double servoReleaseStartPosP = 0.0;
    private final double releasePosP = 0.8;
    private boolean releaseP = false;
    private final double servoReleaseStartPosN = 0.0;
    private final double releasePosN = 0.8;
    private boolean releaseN= false;


    public void init(HardwareMap hwMap) {
        shooterMotorFront = hwMap.get(DcMotorEx.class, "shooterMotorFront");
        shooterMotorFront.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMotorFront.setPower(0);

        shooterMotorFront.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorFront.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotorFront.setVelocityPIDFCoefficients(kP, kI, kD, kF);


        feederMotorP = hwMap.get(DcMotor.class, "feederMotorP");
        feederMotorP.setDirection(DcMotor.Direction.REVERSE);
        feederMotorP.setPower(0);

//        feederMotorN = hwMap.get(DcMotor.class, "feederMotorN");
//        feederMotorN.setDirection(DcMotor.Direction.REVERSE);
//        feederMotorN.setPower(0);
//
//        shooterServoP = hwMap.get(Servo.class, "shooterServoP");
//        shooterServoP.setPosition(servoStartPosP);
//
//        shooterServoN = hwMap.get(Servo.class, "shooterServoN");
//        shooterServoN.setPosition(servoStartPosN);
//
//        shooterReleaseServoP = hwMap.get(Servo.class, "shooterReleaseServoP");
//        shooterReleaseServoP.setPosition(servoReleaseStartPosP);
//
//        shooterReleaseServoN = hwMap.get(Servo.class, "shooterReleaseServoN");
//        shooterReleaseServoN.setPosition(servoReleaseStartPosN);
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
            shooterMotorFront.setPower(0);
        }
    }

    public void feedP(boolean forward, boolean reverse) {
        if (forward) {
            feederMotorP.setPower(1);
        } else if (reverse) {
            feederMotorP.setPower(-1);
        } else {
            feederMotorP.setPower(0);
        }
    }

    public void feedN(boolean forward, boolean reverse) {
        if (forward) {
            feederMotorN.setPower(1);
        } else if (reverse) {
            feederMotorN.setPower(-1);
        } else {
            feederMotorN.setPower(0);
        }
    }

    public void servo_shooterP(boolean up, boolean down) {
        if (up) {
            shooterServoP.setPosition(servoStartPosP + 0.05);
        } else if (down) {
            shooterServoP.setPosition(servoStartPosP - 0.05);
        }
    }

    public void servo_shooterN(boolean up, boolean down) {
        if (up) {
            shooterServoN.setPosition(servoStartPosN + 0.05);
        } else if (down) {
            shooterServoN.setPosition(servoStartPosN - 0.05);
        }
    }

    public void servo_releaseP(boolean releaseP) {
        if (releaseP) {
            shooterReleaseServoP.setPosition(releasePosP);
            releaseP = true;
        } else {
            shooterReleaseServoP.setPosition(0);
            releaseP = false;
        }
    }

    public void servo_releaseN(boolean releaseN) {
        if (releaseN) {
            shooterReleaseServoN.setPosition(releasePosN);
            releaseN = true;
        } else {
            shooterReleaseServoN.setPosition(0);
            releaseN = false;
        }
    }


    public double getRPMFront() {
        return (shooterMotorFront.getVelocity() * 60) / ticksPerRevolution / 2;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double servoPosP() {
        return shooterServoP.getPosition();
    }

    public double servoPosN() {
        return shooterServoN.getPosition();
    }

    public double releasePosP() {
        return shooterReleaseServoP.getPosition();
    }

    public boolean releasedP() {
        return releaseP;
    }

    public double releasePosN() {
        return shooterReleaseServoN.getPosition();
    }

    public boolean releasedN() {
        return releaseN;
    }
}
