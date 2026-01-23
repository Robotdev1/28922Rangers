package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "RangersOfficialTeleop", group = "TeleOp")
public class RangersOfficialTeleop extends LinearOpMode {

    private DcMotor frontRight, frontLeft, backRight, backLeft;
    private DcMotorEx flywheelLeftMotor, flywheelRightMotor;
    private DcMotor intake;
    private DcMotorEx transfer;
    private Servo stopper;

    private static final double STOPPER_CLOSED = 0.25;
    private static final double STOPPER_OPEN = 0.65;

    private static final double TARGET_RPM = 3000;
    private static final int TICKS_PER_REV = 28;

    //kF	Feedforward – main power to reach RPM
    //kP	Corrects steady-state error
    //kI	Fixes long-term drift (usually not needed)
    //kD	Dampens oscillation

    private static final double kP = 0.01;
    private static final double kI = 0.00001;
    private static final double kD = 0;
    private static final double kF = 11.5;

    private static final double FEED_TIME = 0.25;
    private static final double RESET_TIME = 0.2;

    public enum ShooterState {
        IDLE,
        SPIN_UP,
        FEED,
        RESET
    }

    private ShooterState shooterState = ShooterState.IDLE;
    private ElapsedTime shooterTimer = new ElapsedTime();
    private boolean lastShootButton = false;

    @Override
    public void runOpMode() {

        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");

        flywheelLeftMotor  = hardwareMap.get(DcMotorEx.class, "flywheelLeftMotor");
        flywheelRightMotor = hardwareMap.get(DcMotorEx.class, "flywheelRightMotor");
        intake   = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        stopper  = hardwareMap.get(Servo.class, "stopper");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        flywheelLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheelLeftMotor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        flywheelRightMotor.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        stopper.setPosition(STOPPER_CLOSED);

        telemetry.addLine("Shooter Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {


            double drive = -gamepad1.left_stick_y;
            double turn  =  gamepad1.right_stick_x;

            double leftPower  = Range.clip(drive + turn, -1, 1);
            double rightPower = Range.clip(drive - turn, -1, 1);

            frontLeft.setPower(leftPower);
            backLeft.setPower(leftPower);
            frontRight.setPower(rightPower);
            backRight.setPower(rightPower);


            if (gamepad1.right_trigger > 0.1) {
                intake.setPower(1);
            } else if (gamepad1.left_trigger > 0.1) {
                intake.setPower(-1);
            } else {
                intake.setPower(0);
            }


            boolean shootPressed = gamepad1.a;
            boolean shootCommand = shootPressed && !lastShootButton;
            lastShootButton = shootPressed;

            double targetTicksPerSecond = TARGET_RPM * TICKS_PER_REV / 60.0;

            switch (shooterState) {

                case IDLE:
                    flywheelLeftMotor.setVelocity(0);
                    flywheelRightMotor.setVelocity(0);
                    stopper.setPosition(STOPPER_CLOSED);

                    if (shootCommand) {
                        shooterState = ShooterState.SPIN_UP;
                        shooterTimer.reset();
                    }
                    break;

                case SPIN_UP:
                    flywheelLeftMotor.setVelocity(targetTicksPerSecond);
                    flywheelRightMotor.setVelocity(targetTicksPerSecond);

                    double rpmL = flywheelLeftMotor.getVelocity() * 60 / TICKS_PER_REV;
                    double rpmR = flywheelRightMotor.getVelocity() * 60 / TICKS_PER_REV;

                    if ((rpmL >= TARGET_RPM * 0.95 && rpmR >= TARGET_RPM * 0.95)
                            || shooterTimer.seconds() > 1.2) {
                        shooterState = ShooterState.FEED;
                        shooterTimer.reset();
                    }
                    break;

                case FEED:
                    flywheelLeftMotor.setVelocity(targetTicksPerSecond);
                    flywheelRightMotor.setVelocity(targetTicksPerSecond);
                    stopper.setPosition(STOPPER_OPEN);

                    if (shooterTimer.seconds() >= FEED_TIME) {
                        shooterState = ShooterState.RESET;
                        shooterTimer.reset();
                    }
                    break;

                case RESET:
                    stopper.setPosition(STOPPER_CLOSED);

                    if (shooterTimer.seconds() >= RESET_TIME) {
                        shooterState = ShooterState.IDLE;
                    }
                    break;
            }

            telemetry.addData("Shooter State", shooterState);
            telemetry.addData("Target RPM", TARGET_RPM);
            telemetry.addData("Left RPM",
                    flywheelLeftMotor.getVelocity() * 60 / TICKS_PER_REV);
            telemetry.addData("Right RPM",
                    flywheelRightMotor.getVelocity() * 60 / TICKS_PER_REV);
            telemetry.update();
        }
    }
}

