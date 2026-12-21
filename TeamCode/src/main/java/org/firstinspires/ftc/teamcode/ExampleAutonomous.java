package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.paths.*;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Example Autonomous")
public class ExampleAutonomous extends OpMode {

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(0, 0, 90);

    private final Pose[] park = {
            p.of(0, 8, 90),
            p.of(-18, 82, 90),
            p.of(-18, 82, 90),
            p.of(0, 8, 90)
    };

    private int parkIndex;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);


    }

    @Override
    public void init_loop() {
        telemetry.addLine("Select Park Path...");
        telemetry.addLine("Park Path: " + parkIndex);
        telemetry.update();
        if(gamepad1.dpadUpWasPressed()) {
            parkIndex = 0;
            return;
        } else if (gamepad1.dpadDownWasPressed()) {
            parkIndex = 1;
            return;
        } else if (gamepad1.dpadLeftWasPressed()) {
            parkIndex = 2;
            return;
        } else if (gamepad1.dpadRightWasPressed()) {
            parkIndex = 3;
            return;
        }
    }

    @Override
    public void start() {
        telemetry.update();

        schedule(follow(follower, park(parkIndex)));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    private Path park(int i) {
        return line(startPose, park[i]).linear(startPose, park[i]);
    }

}