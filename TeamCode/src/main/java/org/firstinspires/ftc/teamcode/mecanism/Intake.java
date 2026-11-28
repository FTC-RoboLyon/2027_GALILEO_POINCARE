package org.firstinspires.ftc.teamcode.mecanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class Intake {
    private DcMotor intakeMotor;

    private static final double intakePower = 0.9;

    public void init(HardwareMap hwMap) {
        intakeMotor = hwMap.get(DcMotor.class, "intakeMotor");
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        intakeMotor.setPower(0);
    }

    public void grab(boolean forward, boolean backward){
        if (forward) {
            intakeMotor.setPower(intakePower);
        }
        else if (backward) {
                intakeMotor.setPower(-intakePower);
        }

        else {
            intakeMotor.setPower(0);
        }
    }
}


