package org.firstinspires.ftc.teamcode.mecanism;

import android.graphics.drawable.GradientDrawable;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class Turret {
    private DcMotorEx Turret_Motor;
    private double GearRatio = 20;
    private double ticksPerRevolution = 28;
    private double ticksPerDegree = (ticksPerRevolution * GearRatio) / 360.0;
    private double OrientationInDeg = 0;

    public void init(HardwareMap hwMap) {
        Turret_Motor = hwMap.get(DcMotorEx.class, "Turret");
        Turret_Motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Turret_Motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
    public void loop(){
        OrientationInDeg = Turret_Motor.getCurrentPosition() / ticksPerDegree;
    }
    public double getOrientation() {return OrientationInDeg;}
    public double getCurrentPosition() {return Turret_Motor.getCurrentPosition();}
}


