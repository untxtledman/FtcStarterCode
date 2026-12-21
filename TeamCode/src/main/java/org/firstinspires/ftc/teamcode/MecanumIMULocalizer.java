package org.firstinspires.ftc.teamcode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumIMULocalizer implements Localizer {

    // Adjust these constants to match your robot's hardware
    private static final double TICKS_PER_REV = 528.6; //530.4;
    private static final double WHEEL_RADIUS_INCHES = 1.476; // (75mm diameter)
    // Measured: robot actually drove 75" while reporting 72" -> 75 / 72
    private static final double FORWARD_MULTIPLIER = 1.04; // Tune this if forward distance drifts
    private static final double STRAFE_MULTIPLIER = 0.98; // Tune this if strafing distance drifts
    private static final double INCHES_PER_TICK = (2.0 * Math.PI * WHEEL_RADIUS_INCHES) / TICKS_PER_REV;

    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private final IMU imu;

    private Pose currentPose = new Pose(0, 0, 0);
    private Vector currentVelocity = new Vector(0, 0);
    private double angularVelocity = 0;

    private int lastFL, lastFR, lastBL, lastBR;
    private double lastHeading = 0;
    private double headingOffset = 0;
    private long lastTimeNanos;

    public MecanumIMULocalizer(HardwareMap hardwareMap) {
        // 1. Match these names to your Robot Controller configuration
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        // 2. Match motor directions so driving forward gives positive encoder ticks on all 4 wheels
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // 3. Initialize the Control Hub IMU (adjust orientation to match how your hub is mounted)
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
        ));
        imu.initialize(parameters);
        imu.resetYaw();

        resetEncoders();
        lastTimeNanos = System.nanoTime();
    }

    private void resetEncoders() {
        lastFL = frontLeft.getCurrentPosition();
        lastFR = frontRight.getCurrentPosition();
        lastBL = backLeft.getCurrentPosition();
        lastBR = backRight.getCurrentPosition();
    }

    @Override
    public void update() {
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;

        // Read current encoder positions
        int curFL = frontLeft.getCurrentPosition();
        int curFR = frontRight.getCurrentPosition();
        int curBL = backLeft.getCurrentPosition();
        int curBR = backRight.getCurrentPosition();

        // Calculate change in inches per wheel
        double dFL = (curFL - lastFL) * INCHES_PER_TICK;
        double dFR = (curFR - lastFR) * INCHES_PER_TICK;
        double dBL = (curBL - lastBL) * INCHES_PER_TICK;
        double dBR = (curBR - lastBR) * INCHES_PER_TICK;

        lastFL = curFL;
        lastFR = curFR;
        lastBL = curBL;
        lastBR = curBR;

        // Mecanum forward kinematics (+X is forward, +Y is left)
        double dForward = ((dFL + dFR + dBL + dBR) / 4.0) * FORWARD_MULTIPLIER;
        double dLeft = ((-dFL + dFR + dBL - dBR) / 4.0) * STRAFE_MULTIPLIER;

        // Read heading from IMU (+heading is counterclockwise)
        double rawHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double heading = wrapRadians(rawHeading + headingOffset);

        // Use midpoint heading to rotate local robot movement into global field coordinates
        double avgHeading = wrapRadians(lastHeading + wrapRadians(heading - lastHeading) / 2.0);
        double dx = dForward * Math.cos(avgHeading) - dLeft * Math.sin(avgHeading);
        double dy = dForward * Math.sin(avgHeading) + dLeft * Math.cos(avgHeading);

        currentPose = new Pose(
                currentPose.x() + dx,
                currentPose.y() + dy,
                heading
        );

        double vFL = frontLeft.getVelocity() * INCHES_PER_TICK;
        double vFR = frontRight.getVelocity() * INCHES_PER_TICK;
        double vBL = backLeft.getVelocity() * INCHES_PER_TICK;
        double vBR = backRight.getVelocity() * INCHES_PER_TICK;

        double vForward = ((vFL + vFR + vBL + vBR) / 4.0) * FORWARD_MULTIPLIER;
        double vLeft = ((-vFL + vFR + vBL - vBR) / 4.0) * STRAFE_MULTIPLIER;

        double vx = vForward * Math.cos(heading) - vLeft * Math.sin(heading);
        double vy = vForward * Math.sin(heading) + vLeft * Math.cos(heading);
        currentVelocity = new Vector(vx, vy);

        if (dt > 0.0005) {
            double rawAngVel = wrapRadians(heading - lastHeading) / dt;
            angularVelocity = 0.7 * angularVelocity + 0.3 * rawAngVel;
        }


        lastHeading = heading;
    }

    @Override
    public void reset() {

    }

    @Override
    public MotionState state() {
        return MotionState.ofVelocity(
                currentPose,
                new Velocity(currentVelocity.get(0), currentVelocity.get(1), angularVelocity)
        );
    }

    @Override
    public void setPose(Pose setPose) {
        currentPose = setPose;
        double rawHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        headingOffset = wrapRadians(setPose.heading() - rawHeading);
        lastHeading = setPose.heading();
        resetEncoders();
    }

    private double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
