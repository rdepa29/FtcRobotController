package org.firstinspires.ftc.teamcode.drivetrain;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

// combines pinpoint X/Y position and linear velocities with hub IMU heading and yaw velocity
public class CombinedOdometry implements Odometry {
    private final EncoderOdometry imuOdometry;
    private final PinpointOdometry pinpointOdometry;

    public CombinedOdometry(HardwareMap hardwareMap, Drivetrain drivetrain, RobotConfig config) {
        this.imuOdometry = new EncoderOdometry(hardwareMap, drivetrain, config);
        this.pinpointOdometry = new PinpointOdometry(hardwareMap, config);
    }

    public void recalibrate() {
        pinpointOdometry.recalibrate();
    }

    public boolean isReady() {
        return pinpointOdometry.isReady() && imuOdometry.isAvailable();
    }

    @Override
    public void update() {
        pinpointOdometry.update();
        imuOdometry.update();
    }

    @Override
    public Pose getPose() {
        Pose ppPose = pinpointOdometry.getPose();
        Pose imuPose = imuOdometry.getPose();
        return new Pose(ppPose.getX(), ppPose.getY(), imuPose.getHeading());
    }

    @Override
    public double getXVelocity() {
        return pinpointOdometry.getXVelocity();
    }

    @Override
    public double getYVelocity() {
        return pinpointOdometry.getYVelocity();
    }

    @Override
    public double getYawVelocity() {
        return imuOdometry.getYawVelocity();
    }

    @Override
    public void setPose(Pose pose) {
        pinpointOdometry.setPose(pose);
        imuOdometry.setPose(pose);
    }

    @Override
    public String getName() {
        return "combined";
    }

    @Override
    public boolean isAvailable() {
        return pinpointOdometry.isAvailable() && imuOdometry.isAvailable();
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (!isAvailable()) {
            telemetry.addData("Odometry", "combined (DEGRADED - check Pinpoint & Hub IMU)");
        } else {
            telemetry.addData("Odometry", getName());
        }
        telemetry.addData("  Pose", getPose().toString());
        telemetry.addData("  PP Heading", "%.1f deg", pinpointOdometry.getPose().getHeading());
        telemetry.addData("  Hub IMU Heading", "%.1f deg", imuOdometry.getPose().getHeading());
        telemetry.addData("  Velocity", "%.1f, %.1f in/s", getXVelocity(), getYVelocity());
    }
}
