package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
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

import org.firstinspires.ftc.teamcode.TeleOp.Classes.GusBot;
import org.firstinspires.ftc.teamcode.TeleOp.Classes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous (preselectTeleOp = "RGTeleOp")
public class RGGardenAuton2 extends OpMode {
    private Follower follower;
    private GusBot gus;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(60, 9, 270);
    private final Pose gardenPose = p.of(10, 9, 180);
    private final Pose gardenControlPose = p.of(64, 23, 0);
    private final Pose flowerPose = p.of(13, 55, 180);
    private final Pose flowerControlPose = p.of(25, 56, 0);
    private final Pose parkControlPose = p.of(46, 65, 0);
    private final Pose parkPose = p.of(10, 93, 0);
    private Path shootToGarden() {
        return curve(startPose, gardenControlPose, gardenPose).linear(startPose, gardenPose);
    }

    private Path gardenToShoot() {
        return curve(gardenPose, gardenControlPose, startPose).linear(gardenPose, startPose);
    }

    private Path shootToFlower() {
        return curve(startPose, flowerControlPose, flowerPose).linear(startPose, flowerPose);
    }

    private Path flowerToPark() {
        return curve(flowerPose, parkControlPose, parkPose).linear(flowerPose, parkPose);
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


    private Command autoRoutine() {
        return sequential(
                shootPrep,
                waitMs(2000),
                shoot,
                instant(() -> {gus.intake();}),
                race(follow(follower, shootToGarden()),
                     waitMs(3000)),
                waitMs(2000),
                shootPrep,
                instant(() -> {gus.intake();}),
                race(follow(follower, gardenToShoot()),
                        waitMs(5000)),
                instant(() -> {gus.intakeOff();}),
                shoot,
                instant(() -> {gus.intake();}),
                race(follow(follower, shootToFlower()),
                        waitMs(3000)),
                waitMs(3000),
                instant(() -> {gus.intakeOff();}),
                follow(follower, flowerToPark())
        );
    }

    @Override
    public void init() {
        gus = new GusBot();
        gus.init(hardwareMap);
        gus.openNectar();
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        telemetry.addLine("Init Complete. Good Luck Drivers!!");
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
