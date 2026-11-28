package org.firstinspires.ftc.teamcode.mecanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter_V5 {

    private DcMotorEx shooterMotor;
    private DcMotor feederMotor;
    //private Servo shooterServo;

    private  double kP = 33;
    private final double kI = 0.0;
    private final double kD = 0.0;
    private  double kF = 21;
    private static final double ticksPerRevolution = 28;
    private double targetRPM = 3000;

    private double Power = 0.5;


    public void init(HardwareMap hwMap){
        shooterMotor = hwMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMotor.setPower(0);

        shooterMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        feederMotor = hwMap.get(DcMotor.class, "feederMotor");
        feederMotor.setDirection(DcMotor.Direction.REVERSE);
        feederMotor.setPower(0);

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

//    public void adjust_shootPower(boolean increase, boolean decrease){
//        if (increase) {
//            Power = Power + 0.1;
//        }
//        if (decrease) {
//            Power = Power - 0.1;
//        }
//    }
    public void shoot(boolean forward){
        double targetTicksPerSecond = targetRpmToTargetTicksPerSecond();
        if (forward) {
            shooterMotor.setVelocity(targetTicksPerSecond);
        }
        else {
            shooterMotor.setPower(0);
        }
    }
//    public void shoot(boolean forward){
//        if (forward) {
//            shooterMotor.setPower(Power);
//        }
//        else {
//            shooterMotor.setPower(0);
//        }
//    }

    public void feed(boolean forward, boolean reverse) {
        if (forward) {
            feederMotor.setPower(-1);
        }
        else if (reverse) {
            feederMotor.setPower(1);
        }
        else {
            feederMotor.setPower(0);
        }
    }

    public void changeP(boolean augment, boolean decrease) {
        if (augment) {
            kP = kP + 0.5;
        }
        if (decrease) {
            kP = kP - 0.5;
        }
    }

    public void changeF(boolean augment, boolean decrease) {
        if (augment) {
            kF = kF + 0.5;
        }
        if (decrease) {
            kF = kF - 0.5;
        }
    }



    public double getRPM(){ return (shooterMotor.getVelocity() * 60) / ticksPerRevolution; }
    public double getTargetRPM_Power() {return targetRPM;}
    public double getkP() {return kP;}
    public double getkF() {return kF;}

}
