package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.api.Paths.curve;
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
public class RGFlowerAuton extends OpMode {
    private Follower follower;
    private GusBot gus;
    private RGAprilTag aprilTag;
    private boolean manual_exposure_set = false;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(59, 135, 90);
    private final Pose flowerShootPose = p.of(53, 133, 91);
    private final Pose flowerShootControlPose = p.of(59, 115, 0);
    private final Pose parkControlPose = p.of(60, 97, 0);
    private final Pose parkPose = p.of(12, 124, 0);
    private Path shootToFlower() {
        return curve(startPose, flowerShootControlPose, flowerShootPose).linear(startPose, flowerShootPose);
    }

    private Path flowerToShoot() {
        return curve(flowerShootPose, flowerShootControlPose, startPose).linear(flowerShootPose, startPose);
    }

    private Path shootToPark() {
        return curve(startPose, parkControlPose, parkPose).linear(startPose, parkPose);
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

    Command waitForGardenHive = waitUntil(() -> aprilTag.hiveIsUp(false));

    private Command autoRoutine() {
        return sequential(
                shootPrep,
                race(waitForGardenHive, waitMs(15000)),
                conditional(
                        ()-> aprilTag.hiveIsUp(false),
                        sequential(
                                shoot,
                                instant(() -> {gus.intake();}),
                                race(follow(follower, shootToFlower()), waitMs(2000)),
                                waitMs(3000),
                                shootPrep,
                                race(follow(follower, flowerToShoot()), waitMs(2000)),
                                shoot,
                                follow(follower, shootToPark())
                        ),
                        sequential(
                                race(waitForGardenHive, waitMs(5000)),
                                conditional(
                                        ()-> aprilTag.hiveIsUp(true),
                                        sequential(
                                                shoot,
                                                follow(follower, shootToPark())
                                        ),
                                        sequential(
                                                follow(follower, shootToPark())
                                        )
                                )
                        )
                )
        )
    ;}

    @Override
    public void init() {
        gus = new GusBot();
        gus.init(hardwareMap);
        aprilTag = new RGAprilTag();
        aprilTag.initAprilTag(hardwareMap);
        telemetry.addData("Flower Hive Is Up",aprilTag.hiveIsUp(false));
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
