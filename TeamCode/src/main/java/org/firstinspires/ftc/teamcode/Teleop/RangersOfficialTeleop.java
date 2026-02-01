package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

@TeleOp(name="RangersOfficialTeleop", group="Linear Opmode")
public class RangersOfficialTeleop extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooterRight;
    private DcMotorEx shooterLeft;
    private DcMotor intake;
    private DcMotor transfer;
    private Servo blocker;

    private LimelightHelper limelight;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    double closed = 1;
    double open = 0.60;

    @Override
    public void runOpMode() {
        initHardware();

        // Initialize Limelight helper
        limelight = new LimelightHelper();

        waitForStart();

        while (opModeIsActive()) {
            // Get Limelight data (reuse the same limelight object)
            LimelightHelper.LimelightData limelightData = limelight.getData();

            telemetry.addData("LL Target Found", limelightData.tv);
            telemetry.addData("LL Horizontal (tx)", "%.2f", limelightData.tx);
            telemetry.addData("LL Vertical (ty)", "%.2f", limelightData.ty);
            telemetry.addData("LL Area (ta)", "%.2f", limelightData.ta);

            // AprilTag detection
            double x = 0;
            double angle = 0;
            double distance = 0;
            int id = 0;
            List<AprilTagDetection> tags = aprilTag.getDetections();
            for(AprilTagDetection tag: tags){
                if(tag.metadata == null)
                    continue;
                if(tag.id == 20 || tag.id == 24){
                    x = tag.ftcPose.x;
                    angle = tag.ftcPose.bearing;
                    distance = tag.ftcPose.range;
                    id = tag.id;
                }
            }
            telemetry.addData("x",x);
            telemetry.addData("distance",distance);
            telemetry.addData("angle",angle);

            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            if(gamepad1.right_trigger > 0.1){
                blocker.setPosition(closed);
                intake.setPower(1);
                transfer.setPower(1);
            }
            else if(gamepad1.left_trigger > 0.1){
                intake.setPower(-1);
                transfer.setPower(-1);
            }
            else{
                intake.setPower(0);
                transfer.setPower(0);
            }

            if(gamepad1.right_bumper || gamepad1.a){
                transfer.setPower(1);
                intake.setPower(1);
                boolean aligned = false;
                double tolerance = 1;

                if(gamepad1.a){
                    if(id == 20) x-=10;
                    if(id == 24) x+=10;
                }

                if(Math.abs(x) > tolerance){
                    double kp = 0.01;
                    double kf = 0.11;
                    turn = kp * x + kf * Math.signum(x);
                }
                else{
                    aligned = true;
                }

                int target = calcTarget(distance,angle);
                if(gamepad1.a)
                    target = 1800;
                telemetry.addData("target: ",target);
                double currentVelo = shooterRight.getVelocity();

                if(currentVelo < target){
                    shooterRight.setPower(1);
                    shooterLeft.setPower(1);
                    telemetry.addData("currentVelo", currentVelo);
                }
                else{
                    shooterRight.setPower(0);
                    shooterLeft.setPower(0);
                }

                if((aligned || x == 0) && Math.abs(target - currentVelo) < 50){
                    blocker.setPosition(open);
                }
            }
            else{
                shooterRight.setPower(0);
                shooterLeft.setPower(0);
                blocker.setPosition(closed);
            }

            double frpower = drive + turn - strafe;
            double brpower = drive + turn + strafe;
            double flpower = drive - turn + strafe;
            double blpower = drive - turn - strafe;
            frontRight.setPower(frpower);
            backRight.setPower(brpower);
            frontLeft.setPower(flpower);
            backLeft.setPower(blpower);

            telemetry.update();
        }
    }

    int calcTarget(double dist,double ang){
        if(dist > 100){
            return 2000;
        }
        if(dist > 65)
            return 1500;
        return 1400;
    }

    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
    }

    void initHardware(){
        initAprilTag();

        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterright");
        shooterLeft  = hardwareMap.get(DcMotorEx.class, "shooterleft");

        intake   = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        blocker = hardwareMap.get(Servo.class, "blocker");

        // REMOVED: limelight = hardwareMap.get(Limelight3A.class, "limelight");
        // We don't need this anymore since we're using LimelightHelper

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        blocker.setPosition(closed);
    }
}