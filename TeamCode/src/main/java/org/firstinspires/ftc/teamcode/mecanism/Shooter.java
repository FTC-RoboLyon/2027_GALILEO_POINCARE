package org.firstinspires.ftc.teamcode.mecanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {

    private DcMotorEx shooterMotor;
    private DcMotor feederMotor;

    private Servo shooterServo;
    private static final double ticksPerRevolution = 28;
    private double targetRPM = 3000;
    private double servoStartPos = 0.5;  // peut etre entre 0 et 1 je crois a verifier

    public void init(HardwareMap hwMap){
        shooterMotor = hwMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMotor.setPower(0);

        shooterMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        feederMotor = hwMap.get(DcMotor.class, "feederMotor");
        feederMotor.setDirection(DcMotor.Direction.REVERSE);
        feederMotor.setPower(0);

        shooterServo = hwMap.get(Servo.class, "shooterServo");
        shooterServo.setPosition(servoStartPos);
    }
    private double targetRpmToTargetTicksPerSecond() {
        return targetRPM * (ticksPerRevolution / 60);
    }
    public void adjust_shootPower(boolean increase, boolean decrease){
        if (increase) {
            targetRPM = targetRPM + 50;
        }
        if (decrease) {
            targetRPM = targetRPM - 50;
        }
    }
    public void shoot(boolean forward){
        double targetTicksPerSecond = targetRpmToTargetTicksPerSecond();
        if (forward) {
            shooterMotor.setVelocity(targetTicksPerSecond);
        }
        else {
            shooterMotor.setPower(0);
        }
    }

    public void feed(boolean forward, boolean reverse) {
        if (forward) {
            feederMotor.setPower(1);
        }
        else if (reverse) {
            feederMotor.setPower(-1);
        }
        else {
            feederMotor.setPower(0);
        }
    }

    public void servo_shooter(boolean up, boolean down){
        if (up) {
            shooterServo.setPosition(servoStartPos + 0.05);
        }
        else if (down) {
            shooterServo.setPosition(servoStartPos - 0.05);
        }
    }


    public double getRPM(){ return (shooterMotor.getVelocity() * 60) / ticksPerRevolution; }
    public double getTargetRPM() {return targetRPM;}
    public double servoPos() {return shooterServo.getPosition();}
}
