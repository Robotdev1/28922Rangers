package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class PIDFTuningFlyWheel extends OpMode {
    public DcMotorEx flywheelMotorRight;
    public DcMotorEx flywheelMotorLeft;
    public double highVelocity = 1500;
    public double lowVelocity = 900;
    double curTargetVelocity = highVelocity;
    double F = 0;
    double P = 0;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;

    @Override
    public void init() {
        flywheelMotorRight = hardwareMap.get(DcMotorEx.class, "outRight");
        flywheelMotorLeft = hardwareMap.get((DcMotorEx.class), "outLeft");
        flywheelMotorRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotorLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotorRight.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotorLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotorLeft.setPIDFCoefficients((DcMotor.RunMode.RUN_USING_ENCODER), pidfCoefficients);
        flywheelMotorRight.setPIDFCoefficients((DcMotor.RunMode.RUN_USING_ENCODER), pidfCoefficients);
        telemetry.addLine("INIT complete");
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == highVelocity)
            {
                curTargetVelocity = lowVelocity;
            }
            else {
                curTargetVelocity = highVelocity;
            }

        }

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }
        // set new PIDF coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotorLeft.setPIDFCoefficients((DcMotor.RunMode.RUN_USING_ENCODER), pidfCoefficients);
        flywheelMotorRight.setPIDFCoefficients((DcMotor.RunMode.RUN_USING_ENCODER), pidfCoefficients);

        //set velocity
        flywheelMotorRight.setVelocity(curTargetVelocity);
        flywheelMotorLeft.setVelocity(curTargetVelocity);

        double curVelocity = flywheelMotorLeft.getVelocity();
        double curVelocity2 = flywheelMotorRight.getVelocity();
        double error = curTargetVelocity - curVelocity;
        double error2 = curTargetVelocity - curVelocity2;

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity For Right Motor", "%.2f", curVelocity2);
        telemetry.addData("Current Velocity For Left Motor", "%.2f", curVelocity);
        telemetry.addData("Error For Left Motor", "%.2f", curVelocity);
        telemetry.addData("Error for Right Motor", "%.2f", curVelocity2);
        telemetry.addData("Tuning P Value", "%.4f (DPAD U/D)", P);
        telemetry.addData("Tuning F Value", "%.4f (DPAD L/R)", F);
        telemetry.addData("Step Size", "%.4f (B button)", stepSizes[stepIndex]);

    }
}