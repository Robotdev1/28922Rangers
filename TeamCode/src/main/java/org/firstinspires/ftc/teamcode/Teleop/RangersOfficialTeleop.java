package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "RangersOfficialTeleop", group = "TeleOp")
public class RangersOfficialTeleop extends LinearOpMode {

    private DcMotor frontRight, frontLeft, backRight, backLeft;

    private DcMotorEx flywheel;
    private DcMotor intake;
    private Servo stopper;

    private static final double STOPPER_CLOSED = 0.25;
    private static final double STOPPER_OPEN   = 0.65;

    // Shooter tuning
    private static final double TARGET_RPM = 3000;
    private static final int TICKS_PER_REV = 28;

    //kF = increase till its close to target RPM
    //kP = increase till RPM motor stabilizes quicker
    //kD = small values only, does not make it overshoot
    //kI = 0
    private static final double kP = 0;
    private static final double kI = 0;
    private static final double kD = 0;
    private static final double kF = 0;

    private static final double FEED_TIME = 0.25;
    private static final double RESET_TIME = 0.2;

    private enum ShooterState {
        IDLE,
        SPINUP,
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

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake   = hardwareMap.get(DcMotor.class, "intake");
        stopper  = hardwareMap.get(Servo.class, "stopper");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flywheel.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        stopper.setPosition(STOPPER_CLOSED);

        telemetry.addLine("PIDF Shooter Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double drive = -gamepad1.left_stick_y;
            double turn  = gamepad1.right_stick_x;

            double leftPower  = drive + turn;
            double rightPower = drive - turn;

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

            double targetTicksPerSecond =
                    TARGET_RPM * TICKS_PER_REV / 60.0;

            switch (shooterState) {

                case IDLE:
                    flywheel.setVelocity(0);
                    stopper.setPosition(STOPPER_CLOSED);

                    if (shootCommand) {
                        shooterState = ShooterState.SPINUP;
                        shooterTimer.reset();
                    }
                    break;

                case SPINUP:
                    flywheel.setVelocity(targetTicksPerSecond);

                    double currentRPM =
                            flywheel.getVelocity() * 60 / TICKS_PER_REV;

                    if (currentRPM >= TARGET_RPM * 0.95 || shooterTimer.seconds() > 1.2) {
                        shooterState = ShooterState.FEED;
                        shooterTimer.reset();
                    }
                    break;

                case FEED:
                    flywheel.setVelocity(targetTicksPerSecond);
                    stopper.setPosition(STOPPER_OPEN);

                    if (shooterTimer.seconds() >= FEED_TIME) {
                        shooterState = ShooterState.RESET;
                        shooterTimer.reset();
                    }
                    break;

                case RESET:
                    flywheel.setVelocity(targetTicksPerSecond);
                    stopper.setPosition(STOPPER_CLOSED);

                    if (shooterTimer.seconds() >= RESET_TIME) {
                        shooterState = ShooterState.IDLE;
                    }
                    break;
            }

            telemetry.addData("Shooter State", shooterState);
            telemetry.addData("Target RPM", TARGET_RPM);
            telemetry.addData("Current RPM",
                    flywheel.getVelocity() * 60 / TICKS_PER_REV);
            telemetry.addData("kP", kP);
            telemetry.addData("kF", kF);
            telemetry.update();
        }
    }
}
