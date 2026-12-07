package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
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

import org.firstinspires.ftc.teamcode.TeleOp.Classes.GusBot;
import org.firstinspires.ftc.teamcode.TeleOp.Classes.OpModeStorage;
import org.firstinspires.ftc.teamcode.TeleOp.Classes.RGAprilTag;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous (preselectTeleOp = "RGTeleOp")
public class RGGardenAutonSolo extends OpMode {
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
    private final Pose flowerParkControlPose = p.of(54, 70, 0);
    private final Pose shootParkControlPose = p.of(30, 20, 0);
    private final Pose parkPose = p.of(12, 95, 0);
    private final Pose flowerSideShootPose = p.of(60, 134, 90);
    private final Pose preFlowerSideShootPose = p.of(60, 125, 90);
    private final Pose prePreFlowerSideShootPathPose = p.of(63, 10, 270);
    private final Pose flowerSideShootParkControlPose = p.of(44, 95, 0);
    private final Pose flowerSidePickupPose = p.of(55, 133, 91);
    private final Pose flowerSideShootToFlowerSidePickupControlPose = p.of(58, 100, 0);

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
        return curve(startPose, shootParkControlPose, parkPose).linear(startPose, parkPose);
    }

    private Path flowerToPark() {
        return curve(flowerPose, flowerParkControlPose, parkPose).linear(flowerPose, parkPose);
    }

    private Path shootToPrePreFlowerSideShoot() {
        return line(startPose, prePreFlowerSideShootPathPose).constant(startPose);
    }
    private Path prePreFlowerSideShootToPreFlowerSideShoot() {
        return line(prePreFlowerSideShootPathPose, preFlowerSideShootPose).constant(prePreFlowerSideShootPathPose);
    }

    private Path preFlowerSideShootToFlowerSideShoot() {
        return line(preFlowerSideShootPose, flowerSideShootPose).constant(flowerSideShootPose);
    }
    private Path flowerSideShootToPark() {
        return curve(flowerSideShootPose, flowerSideShootParkControlPose, parkPose).linear(flowerSideShootPose, parkPose);
    }
    private Path flowerToShoot() {
        return curve(flowerPose, flowerControlPose, startPose).linear(flowerPose, startPose);
    }
    private Path flowerSideShootToFlowerSidePickup() {
        return curve(flowerSideShootPose, flowerSideShootToFlowerSidePickupControlPose, flowerSidePickupPose).linear(flowerSideShootPose, flowerSidePickupPose);
    }
    private Path flowerSidePickupToFlowerSideShoot() {
        return curve(flowerSidePickupPose, flowerSideShootToFlowerSidePickupControlPose, flowerSideShootPose).linear(flowerSidePickupPose, flowerSideShootPose);
    }

    Command shoot = sequential(
            instant(() -> {gus.shoot();}),
            waitMs(2000),
            instant(() -> {gus.shootersOff();}),
            instant(() -> {gus.closeGates();})
    );

    Command shootPrep = sequential(
            instant(() -> {gus.shootersOn();}),
            instant(() -> {gus.intakeOff();})
    );
    Command waitForGardenHive = waitUntil(() -> aprilTag.hiveIsUp(true));

    private Command autoRoutine() {
        return sequential(
                //shoot from beginning
                shootPrep,
                waitMs(1500),
                shoot,
                instant(() -> {gus.intake();}),
                race(follow(follower, shootToGarden()), waitMs(3000)),
                race(follow(follower, gardenToPostGarden()), waitMs(750)),
                waitMs(1000),
                shootPrep,
                race(follow(follower, postGardenToShoot()), waitMs(3000)),
                conditional(
                        ()-> aprilTag.hiveIsUp(true),
                        sequential(
                                shoot,
                                instant(() -> {gus.intake();}),
                                race(follow(follower, shootToFlower()), waitMs(4000)),
                                waitMs(1500),
                                instant(() -> {gus.intakeOff();}),
                                follow(follower, flowerToShoot()),
                                shootPrep
                        ),
                        waitMs(0)
                ),
                waitMs(500),
                conditional(
                        ()-> aprilTag.hiveIsUp(true),
                        sequential(
                                shoot,
                                follow(follower, shootToPark())
                        ),
                        sequential(
                                instant(() -> {gus.intake();}),
                                race(follow(follower, shootToPrePreFlowerSideShoot()), waitMs(500)),
                                race(follow(follower, prePreFlowerSideShootToPreFlowerSideShoot()), waitMs(3000)),
                                shootPrep,
                                race(follow(follower, preFlowerSideShootToFlowerSideShoot()), waitMs(1000)),
                                waitMs(500),
                                shoot,
                                instant(() -> {gus.intake();}),
                                waitMs(150),
                                race(follow(follower, flowerSideShootToFlowerSidePickup()), waitMs(2000)),
                                waitMs(2000),
                                shootPrep,
                                race(follow(follower, flowerSidePickupToFlowerSideShoot()), waitMs(2000)),
                                waitMs(500),
                                shoot,
                                race(follow(follower, flowerSideShootToPark()), waitMs(3000))
                        )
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
