package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mecanism.Intake;

import org.firstinspires.ftc.teamcode.mecanism.Shooter_V3;


// moteur intake = intakeMotor
// moteur shooter = shooterMotor
// servo shooter = shooterServo

// attention a bien mettre le servo en servo a position et il faut verfifier que les positoins du servo sont bien entre 0 et 1 si cela n`est pas le cas i faudra le changer dans shooter
@Disabled
@TeleOp
public class TeleOp3 extends OpMode {
    private Intake intake = new Intake();
    private Shooter_V3 shooter = new Shooter_V3();

    public void init() {
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
    }

    public void loop() {
        shooter.shoot(gamepad1.right_trigger_pressed);
        shooter.shoot(gamepad2.right_trigger_pressed);
        intake.grab(gamepad1.left_bumper, gamepad1.right_bumper);
        intake.grab(gamepad2.left_bumper, gamepad1.right_bumper);
        shooter.servo_shooterP(gamepad1.y, gamepad1.a);
        shooter.servo_shooterN(gamepad2.y, gamepad1.a);
        shooter.feedP(gamepad1.dpad_down, gamepad1.dpad_up);
        shooter.feedN(gamepad2.dpad_down, gamepad2.dpad_up);
        shooter.adjust_shootPower(gamepad1.dpadLeftWasPressed(), gamepad1.dpadRightWasPressed());
        shooter.adjust_shootPower(gamepad2.dpadLeftWasPressed(), gamepad2.dpadRightWasPressed());
        shooter.servo_releaseP(gamepad1.b);
        shooter.servo_releaseN(gamepad2.b);




        telemetry.addData("Target RPM: ", "%.1f", shooter.getTargetRPM());
        telemetry.addData("Current RPM: ", "%.1f", shooter.getRPMFront());
        telemetry.addData("Servo Position: ", "%.1f", shooter.servoPosP());
        telemetry.addData("Servo Position: ", "%.1f", shooter.servoPosN());
        telemetry.addData("Servo Release Position: ", "%.1f", shooter.releasePosP());
        telemetry.addData("Released", shooter.releasedP());
        telemetry.addData("Servo Release Position: ", "%.1f", shooter.releasePosN());
        telemetry.addData("Released", shooter.releasedN());
        telemetry.update();
    }
}

