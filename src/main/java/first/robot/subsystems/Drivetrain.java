package first.robot.subsystems;

import static org.wpilib.units.Units.*;

import java.util.function.DoubleSupplier;

import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.drive.DifferentialDrive;
import choreo.trajectory.DifferentialSample;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.controller.LTVUnicycleController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.DifferentialDriveOdometry;
import org.wpilib.math.kinematics.DifferentialDriveWheelVelocities;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.xrp.XRPGyro;
import org.wpilib.xrp.XRPMotor;

import first.robot.Constants;

public class Drivetrain implements Mechanism {
    private final XRPMotor motorLeft = new XRPMotor(Constants.Drivetrain.PORT_LEFTMOTOR);
    private final XRPMotor motorRight = new XRPMotor(Constants.Drivetrain.PORT_RIGHTMOTOR);
    private final QuadratureEncoder leftEncoder = new QuadratureEncoder(Constants.Drivetrain.LEFTENCODER_A, Constants.Drivetrain.LEFTENCODER_B);
    private final QuadratureEncoder rightEncoder = new QuadratureEncoder(Constants.Drivetrain.RIGHTENCODER_A, Constants.Drivetrain.RIGHTENCODER_B);
    private final XRPGyro gyro = new XRPGyro();
    private final DifferentialDrive xrpDrive = new DifferentialDrive(motorLeft::setThrottle, motorRight::setThrottle);
    private final DifferentialDriveOdometry odometry;
    private final Distance wheelDiameter = Millimeters.of(Constants.Drivetrain.WHEEL_DIAMETER_MM);
    private final Distance wheelCircumference = wheelDiameter.times(Math.PI);
    private final double encCountsPerRotation = Constants.Drivetrain.ENC_COUNTS_PER_ROTATION;
    private final LinearVelocity maxSpeed = MetersPerSecond.of(Constants.Drivetrain.MAX_SPEED_MPS);
    private final Distance trackWidth = Millimeters.of(Constants.Drivetrain.TRACK_WIDTH_MM);
    private final Field2d field2d;

    private final DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(trackWidth);

    private final Timer timer = new Timer();

    private boolean odomReset = false;
    
    // TODO: CLEAN UP CODE

    // unicycle controller for following trajectories
    private final LTVUnicycleController controller = new LTVUnicycleController(0.02);

    public Drivetrain(Field2d field) {
        motorRight.setInverted(true);

        // we use meters now.
        leftEncoder.setDistancePerPulse(wheelCircumference.div(encCountsPerRotation).in(Meters));
        rightEncoder.setDistancePerPulse(wheelCircumference.div(encCountsPerRotation).in(Meters));
        odometry  = new DifferentialDriveOdometry(
            gyro.getRotation2d(), 
            leftEncoder.getDistance(), 
            rightEncoder.getDistance(),
            Pose2d.ZERO
        );
        field2d = field;
        timer.start();
    }

    public void periodic() {
        // reset odometry after 2 seconds to give time for data to come in before resetting and updating pose
        if (!odomReset) {
            if (timer.get() < 2.0) {
                return;
            }
            resetOdometry(Pose2d.ZERO);
            odomReset = true;
        }

        odometry.update(gyro.getRotation2d(), leftEncoder.getDistance(), rightEncoder.getDistance());
        field2d.setRobotPose(odometry.getPose());
    }

    public void followTrajectory(DifferentialSample sample) {
        // Get the current pose of the robot
        Pose2d pose = getPose();

        // Get the velocity feedforward specified by the sample
        ChassisVelocities ff = sample.getChassisVelocities();

        // Generate the next velocities for the robot
        ChassisVelocities velocities = controller.calculate(
            pose,
            sample.getPose(),
            ff.vx,
            ff.omega
        );

        DifferentialDriveWheelVelocities wheelVelocities = kinematics.toWheelVelocities(velocities);
        xrpDrive.tankDrive(
            Math.clamp(wheelVelocities.left/maxSpeed.in(MetersPerSecond), -1.0, 1.0), 
            Math.clamp(wheelVelocities.right/maxSpeed.in(MetersPerSecond), -1.0, 1.0),
            false
        );
    }

    public Pose2d getPose() {
        return odometry.getPose();
    }

    public Rotation2d getHeading() {
        return gyro.getRotation2d();
    }

    public Command idle() {
        return stop();
    }

    public Command stop() {
        return runRepeatedly(() -> xrpDrive.tankDrive(0.0, 0.0)).named("Stop");
    }

    public Command arcadeDriveCmd(DoubleSupplier xPower, DoubleSupplier rotPower) {
        return runRepeatedly(() -> {
            xrpDrive.arcadeDrive(xPower.getAsDouble(), rotPower.getAsDouble());
        }).named("Arcade Drive");
    }

    public void resetOdometry(Pose2d pose) {
        odometry.resetPosition(
            gyro.getRotation2d(),
            leftEncoder.getDistance(),
            rightEncoder.getDistance(),
            pose);
    }
}
