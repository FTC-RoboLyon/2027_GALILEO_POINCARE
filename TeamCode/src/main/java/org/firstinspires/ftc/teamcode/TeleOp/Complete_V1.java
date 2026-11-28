package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mecanism.BaseMecanumField;
import org.firstinspires.ftc.teamcode.mecanism.Intake;
import org.firstinspires.ftc.teamcode.mecanism.Shooter_V5;
import org.firstinspires.ftc.teamcode.mecanism.Turret;


// moteur intake = intakeMotor
// moteur shooter = shooterMotor
// servo shooter = shooterServo


//expansion:
//0= shooter
//1= intake
//2= feeder
//3= tourelle

// attention a bien mettre le servo en servo a position et il faut verfifier que les positoins du servo sont bien entre 0 et 1 si cela n`est pas le cas i faudra le changer dans shooter

@TeleOp
public class Complete_V1 extends OpMode {
        private Intake intake = new Intake();
        private BaseMecanumField mecanum = new BaseMecanumField();
        private Shooter_V5 shooter = new Shooter_V5();
        private Turret turret = new Turret();


    public void init() {
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        mecanum.init(hardwareMap);
        turret.init(hardwareMap);
    }

    public void loop() {

        //mecanum.deactivate(gamepad1.y);
        intake.grab(gamepad1.left_bumper, gamepad1.right_bumper);
        shooter.shoot(gamepad1.right_trigger_pressed);
        shooter.feed(gamepad1.dpad_up, gamepad1.dpad_down);
        shooter.adjust_shootPower(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());
        mecanum.drive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        shooter.changeP(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
        shooter.changeF(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());




        telemetry.addData("Released", mecanum.isRelative());
        telemetry.addData("Heading", mecanum.heading());
        telemetry.addData("Target RPM / Power: ", "%.1f", shooter.getTargetRPM_Power());
        telemetry.addData("Current RPM: ", "%.1f", shooter.getRPM());
        telemetry.addData("Turret Position: ", "%.1f", turret.getOrientation());
        telemetry.addData("kP: ", shooter.getkP());
        telemetry.addData("kF: ", shooter.getkF());
        telemetry.update();
    }
}

