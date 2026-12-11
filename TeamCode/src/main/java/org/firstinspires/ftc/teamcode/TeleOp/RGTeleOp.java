package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Classes.GusBot;
import org.firstinspires.ftc.teamcode.Classes.HiveTargeting;
import org.firstinspires.ftc.teamcode.Classes.OpModeStorage;
import org.firstinspires.ftc.teamcode.Classes.RGAprilTag;
import org.firstinspires.ftc.teamcode.TeleOp.Prism.OtherPrism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class RGTeleOp extends OpMode {
    FtcDashboard dashboard = FtcDashboard.getInstance();
    Telemetry dashboardTelemetry = dashboard.getTelemetry();

    private Follower follower;
    private GusBot gus;
    //private RGAprilTag aprilTag;
    private boolean manual_exposure_set= false;
    private boolean slowMode;
    private boolean holdMode;
    private boolean autoAim;
    private final PIDController headingController = new PIDController(2.0, 0.0, 0.1);
    private HiveTargeting hiveTargeting;
    private double targetHeading;
    private ElapsedTime blockerRunTime = new ElapsedTime();
    private ElapsedTime gameRunTime = new ElapsedTime();
    private GoBildaPrismDriver prism;

    @Override
    public void init() {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        follower = Constants.create(hardwareMap);
        gus = new GusBot();
        gus.init(hardwareMap);
        //aprilTag = new RGAprilTag();
        //aprilTag.initAprilTag(hardwareMap);
        slowMode = false;
        holdMode = true;
        autoAim = false;
        hiveTargeting = new HiveTargeting();
        telemetry.addLine("Init Complete. Good Luck Drivers!!");
        telemetry.update();
    }

//    @Override
//    public void init_loop() {
//        if (!manual_exposure_set) {
//            manual_exposure_set = aprilTag.setManualExposure(2, 225, telemetry);
//        } else {
//            aprilTag.detectionAprilTag(telemetry);
//            telemetry.addData("FLOWER HIVE IS UP",aprilTag.hiveIsUp(false));
//            telemetry.addData("GARDEN HIVE IS UP",aprilTag.hiveIsUp(true));
//
//        }
//        telemetry.update();
//    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        gameRunTime.reset();
    }

    @Override
    public void loop() {
        double multiplier = 1.0;
        if (slowMode) {
            multiplier = 0.4;
        }

        Pose robotPose = follower.pose(); // returns a Pose object

        double distanceToHive = hiveTargeting.calculateDistanceToClosestTarget(robotPose);
        gus.adjustShooterVelocity(distanceToHive);

        //Diving Function
        DrivePowers powers = new DrivePowers(
                -gamepad1.left_stick_y * multiplier,
                -gamepad1.left_stick_x * multiplier,
                -gamepad1.right_stick_x * multiplier);


        if (autoAim) {
            //Hive Targeting Function
            targetHeading = hiveTargeting.calculateAngleToClosestTarget(robotPose) + Math.PI;

            //Hive Targeting Joystick Driving Function
            if (Math.hypot(gamepad1.right_stick_x, gamepad1.right_stick_y) > 0.4) {
                targetHeading = Math.atan2(-gamepad1.right_stick_x, -gamepad1.right_stick_y);
            }
            //Hive Targeting Driving
            powers = ManualDrive.headingLock(follower, headingController, powers, targetHeading);
            gus.indcatorSetGreen();

        } else {
            gus.indcatorSetRed();
        }
        //Normal driving
        powers = ManualDrive.fieldCentric(
                powers,
                follower.pose().heading()
        );


        if (holdMode) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
        follower.update();


        //GamePad 1

        //Intake
        if (gamepad1.rightBumperWasPressed()) {
            gus.intake();
        }

        if (gamepad1.rightTriggerWasPressed()) {
            gus.outtake();
        }

        if (gamepad1.leftBumperWasPressed()) {
            gus.intakeOff();
        }

        //Boolean Functions
        if (gamepad1.leftTriggerWasPressed()) {
            slowMode = !slowMode;
        }

        if (gamepad1.rightStickButtonWasPressed()) {
            holdMode = !holdMode;
        }

        if (gamepad1.aWasPressed()) {
            autoAim = !autoAim;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            //Reset Heading to 0
            follower.setPose(new Pose(follower.pose().x(), follower.pose().y(), 0));
        }

        if (gamepad1.dpadRightWasPressed()) {
            //Reset Position on Field
            follower.setPose(new Pose(9, 134.6, follower.pose().heading()));
        }


        //Gamepad 2

        //Shooters
        if (gamepad2.aWasPressed()) {
            gus.shootersOn();
        }

        if (gamepad2.bWasPressed()) {
            gus.shootersOff();
            gus.closeGates();
            autoAim = false;
        }

        if (gamepad2.xWasPressed()) {
            gus.setValueShootersOn();
        }

        if (gamepad2.yWasPressed()) {
            gus.setValueShootersOff();
            gus.closeGates();
        }

        //Blocker
        if (gamepad2.yWasPressed()) {
            gus.blockerUp();
            blockerRunTime.reset();
        }

        if (gamepad2.xWasPressed()) {
            gus.blockerDown();
            blockerRunTime.reset();
        }

        if (gamepad2.right_stick_y < -0.4) {
            // Negitive numbers are forwards on the joystick
            gus.blockerUp();
            blockerRunTime.reset();
        }
        else if (gamepad2.right_stick_y > 0.4) {
            // Positive numbers are Backwards on the joystick
            gus.blockerDown();
            blockerRunTime.reset();
        }
        else {
            gus.blockerOff();
        }

        if (blockerRunTime.seconds() > GusBot.BLOCKER_POS_TIME) {
            gus.blockerOff();
        }

        //Shooter Gates
        if (gamepad2.dpadUpWasPressed()) {
            gus.shoot();
        }

        if (gamepad2.dpadDownWasPressed()) {
            gus.closeGates();
        }

        if (gamepad2.leftBumperWasPressed()) {
            gus.openPollen();
        }

        if (gamepad2.leftTriggerWasPressed()) {
            gus.closePollen();
        }

        if (gamepad2.rightBumperWasPressed()) {
            gus.openNectar();
        }

        if (gamepad2.rightTriggerWasPressed()) {
            gus.closeNectar();
        }

        //End Lighting

        // 0 is Green, 1 is Rainbow, 2 is RedBlink, 3 is RainbowSnake, 4 is Yellow, 5 is Violet.

        if (gameRunTime.seconds() > 60 && gameRunTime.seconds() < 65) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_1);
        }

        if (gameRunTime.seconds() > 65 && gameRunTime.seconds() < 90) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_4);
        }

        if (gameRunTime.seconds() > 90 && gameRunTime.seconds() < 95) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_3);
        }

        if (gameRunTime.seconds() > 95 && gameRunTime.seconds() < 115) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_5);
        }

        if (gameRunTime.seconds() > 115 && gameRunTime.seconds() < 120) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_2);
        }

        if (gameRunTime.seconds() > 120) {
            prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        }

        //FTC Dash Telemetry
        dashboardTelemetry.addLine("Driver Data:");
        dashboardTelemetry.addData("Robot X", robotPose.x());
        dashboardTelemetry.addData("Robot Y", robotPose.y());
        dashboardTelemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        dashboardTelemetry.addData("Target Heading", targetHeading);
        dashboardTelemetry.addLine(" ");
        dashboardTelemetry.addLine("Operator Data:");
        dashboardTelemetry.addData("Pollen Velocity", gus.getPollenVelocity());
        dashboardTelemetry.addData("Nectar Velocity", gus.getNectarVelocity());
        dashboardTelemetry.addData("Pollen", gus.getPollenVelocity() > 1575 ? "READY" : "NOT_READY");
        dashboardTelemetry.addData("Nectar", gus.getNectarVelocity() > 1600 ? "READY" : "NOT_READY");
        dashboardTelemetry.addData("Distance To Hive", hiveTargeting.calculateDistanceToClosestTarget(robotPose));
        dashboardTelemetry.update();

        //Driver Hub Telemetry
        telemetry.addLine("Driver Data:");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Target Heading", targetHeading);
        telemetry.addData("holdMode", holdMode);
        hiveTargeting.outputTelemetry(telemetry);
        telemetry.addLine(" ");
        telemetry.addLine("Operator Data:");
        telemetry.addData("Pollen Velocity", gus.getPollenVelocity());
        telemetry.addData("Nectar Velocity", gus.getNectarVelocity());
        telemetry.addData("Pollen", gus.getPollenVelocity() > 1575 ? "READY" : "NOT_READY");
        telemetry.addData("Nectar", gus.getNectarVelocity() > 1600 ? "READY" : "NOT_READY");
        telemetry.addData("Distance To Hive", hiveTargeting.calculateDistanceToClosestTarget(robotPose));
        telemetry.update();
    }
}
