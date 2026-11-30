package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.drivetrain.CombinedOdometry;
import org.firstinspires.ftc.teamcode.drivetrain.DifferentialDrive;
import org.firstinspires.ftc.teamcode.drivetrain.Drive;
import org.firstinspires.ftc.teamcode.drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.drivetrain.EncoderOdometry;
import org.firstinspires.ftc.teamcode.drivetrain.MecanumDrive;
import org.firstinspires.ftc.teamcode.drivetrain.Odometry;
import org.firstinspires.ftc.teamcode.drivetrain.PinpointOdometry;
import org.firstinspires.ftc.teamcode.drivetrain.Pose;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.util.Angle;
import org.firstinspires.ftc.teamcode.util.Length;

// builds each module the first time an opmode asks for it
// https://ftc-docs.firstinspires.org/en/latest/ftc_sdk/overview/index.html
public class Robot {
    // which mixing to build, change this one line when the drivetrain changes
    public enum Chassis { MECANUM, DIFFERENTIAL }

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private final RobotConfig config;
    private final Chassis chassis;
    private final Intake intake;

    private Drivetrain drivetrain;
    private Odometry odometry;
    private Drive drive;
    private Pose startPose;
    private boolean calibrating;
    private final ElapsedTime settle = new ElapsedTime();

    // the pinpoint reset is asynchronous, a pose written before it lands is thrown away
    private static final double PINPOINT_SETTLE_MS = 300;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, RobotConfig config, Chassis chassis) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.config = config;
        this.chassis = chassis;
        this.startPose = config.startPose();
        this.intake = new Intake(hardwareMap, config);
    }

    public Intake intake() { return intake; }

    /// lazy modules
    // the drivetrain's motor mixing, built on first use
    public Drivetrain drivetrain() {
        if (drivetrain == null) {
            drivetrain = chassis == Chassis.DIFFERENTIAL ? new DifferentialDrive(hardwareMap, config) : new MecanumDrive(hardwareMap, config);
            if (!drivetrain.isAvailable()) { telemetry.addData( "Robot", "WARNING: drivetrain is missing motors. Check the names in RobotConfig against hardware.xml." ); }
        }
        return drivetrain;
    }

    // where the robot thinks it is, built on first use
    // prefers a pinpoint, falls back to encoders
    public Odometry odometry() {
        if (odometry == null) {
            if (config.useCombined) {
                CombinedOdometry combined = new CombinedOdometry(hardwareMap, drivetrain(), config);
                if (combined.isAvailable()) { odometry = combined; }
            }
            if (odometry == null && config.usePinpoint) {
                PinpointOdometry pinpoint = new PinpointOdometry(hardwareMap, config);
                if (pinpoint.isAvailable()) { odometry = pinpoint; }
            }
            if (odometry == null) { odometry = new EncoderOdometry(hardwareMap, drivetrain(), config); }
        }
        return odometry;
    }

    // the high level drivetrain, pulls in both of the above
    public Drive drive() {
        if (drive == null) { drive = new Drive(drivetrain(), odometry(), config); }
        return drive;
    }

    /// lifecycle
    // declares where the robot starts, in field coordinates
    // coordinates are in the units set in RobotConfig
    public void setStartPose(double x, double y, double heading) { this.startPose = new Pose(x, y, heading, config.distanceUnit, config.angleUnit); }

    public void setStartPose(Length x, Length y, Angle heading) { this.startPose = new Pose(x, y, heading); }

    // puts the pose back at the declared start, teleop use only
    public void resetToStartPose() { drive().resetEncodersAndPose(startPose != null ? startPose : config.startPose()); }

    // called once per loop from init_loop while the robot is still held
    // the only safe place to wait on pinpoint calibration
    public void startUp() {
        Odometry current = odometry();
        if (current instanceof PinpointOdometry) {
            PinpointOdometry pinpoint = (PinpointOdometry) current;
            if (startPose == null) { return; }
            if (!calibrating) {
                if (!pinpoint.isReady()) { return; }
                // recalibrate first, the other order throws the pose away
                pinpoint.recalibrate();
                calibrating = true;
                settle.reset();
                return;
            }
            if (!pinpoint.isReady() || settle.milliseconds() < PINPOINT_SETTLE_MS) { return; }
            pinpoint.setPose(startPose);
            startPose = null;
            return;
        }
        // the encoder fallback has nothing to calibrate
        if (startPose != null) { current.setPose(startPose); startPose = null; }
    }

    // called at the end of every opmode, stops the motors unconditionally
    public void shutDown() {
        if (drive != null) { drive.stop(); }
        else if (drivetrain != null) { drivetrain.stop(); }
        intake.stop();
    }

    public RobotConfig getConfig() { return config; }

    public Chassis getChassis() { return chassis; }

    public void addTelemetry(Telemetry telemetryTo) {
        telemetryTo.addData("Chassis", chassis);
        if (drive != null) { drive.addTelemetry(telemetryTo); }
        else { drivetrain().addTelemetry(telemetryTo); odometry().addTelemetry(telemetryTo); }
    }
}
