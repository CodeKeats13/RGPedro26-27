package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Classes.GusBot;
import org.firstinspires.ftc.teamcode.Classes.OpModeStorage;
import org.firstinspires.ftc.teamcode.Classes.RGAprilTag;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous (preselectTeleOp = "RGTeleOp")
public class RGGardenAutonSafe extends OpMode {
    private Follower follower;
    private GusBot gus;
    private RGAprilTag aprilTag;
    private boolean manual_exposure_set = false;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(60, 9, 270);
    private final Pose gardenPose = p.of(10, 10, 180);
    private final Pose postGardenPose = p.of(12, 10, 180);
    private final Pose gardenControlPose = p.of(64, 17, 0);
    private final Pose flowerPose = p.of(13, 55, 180);
    private final Pose flowerControlPose = p.of(28, 56, 0);
    private final Pose parkFlowerControlPose = p.of(54, 70, 0);
    private final Pose parkShootControlPose = p.of(30, 20, 0);
    private final Pose parkPose = p.of(14, 95, 0);
    private Path shootToGarden() {
        return curve(startPose, gardenControlPose, gardenPose).linear(startPose, gardenPose);
    }

    private Path gardenToPostGarden() {
        return line(gardenPose, postGardenPose).constant(gardenPose);
    }

    private Path postGardenToShoot() {
        return curve(postGardenPose, gardenControlPose, startPose).linear(postGardenPose, startPose);
    }

    private Path shootToFlower() {
        return curve(startPose, flowerControlPose, flowerPose).linear(startPose, flowerPose);
    }

    private Path shootToPark() {
        return curve(startPose, parkShootControlPose, parkPose).linear(startPose, parkPose);
    }

    private Path flowerToPark() {
        return curve(flowerPose, parkFlowerControlPose, parkPose).linear(flowerPose, parkPose);
    }

    Command shoot = sequential(
            instant(() -> {gus.shoot();}),
            waitMs(2000),
            instant(() -> {gus.setValueShootersOff();}),
            instant(() -> {gus.closeGates();})
    );

    Command shootPrep = sequential(
            instant(() -> {gus.setValueShootersOn();}),
            instant(() -> {gus.intakeOff();})
    );


    private Command autoRoutine() {
        return sequential(
                //shoot from beginning
                shootPrep,
                waitMs(1500),
                shoot,
                instant(() -> {gus.intake();}),
                race(follow(follower, shootToGarden()), waitMs(2000)),
                race(follow(follower, gardenToPostGarden()), waitMs(500)),
                waitMs(1500),
                shootPrep,
                race(follow(follower,postGardenToShoot()), waitMs(2000)),
                conditional(
                        ()-> aprilTag.hiveIsUp(true),
                        sequential(
                                shoot,
                                instant(() -> {gus.intake();}),
                                race(follow(follower, shootToFlower()), waitMs(3000)),
                                waitMs(2000),
                                instant(() -> {gus.intakeOff();}),
                                follow(follower, flowerToPark())
                        ),
                        follow(follower, shootToPark())
                )
        );
    }

    @Override
    public void init() {
        gus = new GusBot();
        gus.init(hardwareMap);
        aprilTag = new RGAprilTag();
        aprilTag.initAprilTag(hardwareMap);
        telemetry.addData("Garden Hive is Up",aprilTag.hiveIsUp(true));
        gus.openNectar();
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        telemetry.addLine("Init Complete. Good Luck Drivers!!");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (!manual_exposure_set) {
            manual_exposure_set = aprilTag.setManualExposure(2, 225, telemetry);
        } else {
            aprilTag.detectionAprilTag(telemetry);
            telemetry.addData("Garden Hive is Up",aprilTag.hiveIsUp(true));
            telemetry.addData("Flower Hive is Up",aprilTag.hiveIsUp(false));
        }
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("pollenVelocity", gus.getPollenVelocity());
        telemetry.addData("nectarVelocity", gus.getNectarVelocity());
        telemetry.addData("Pollen", gus.getPollenVelocity() > 1600 ? "READY" : "NOT_READY");
        telemetry.addData("Nectar", gus.getNectarVelocity() > 1600 ? "READY" : "NOT_READY");
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
