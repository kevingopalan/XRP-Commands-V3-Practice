package first.robot.subsystems;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.controller.LTVUnicycleController;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.DifferentialDriveOdometry;
import org.wpilib.math.kinematics.DifferentialDriveWheelVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.xrp.XRPGyro;
import org.wpilib.xrp.XRPMotor;

import choreo.trajectory.DifferentialSample;
import first.robot.Constants;

public class Drivetrain implements Mechanism {
    private final XRPMotor motorLeft = new XRPMotor(Constants.Drivetrain.PORT_LEFTMOTOR);
    private final XRPMotor motorRight = new XRPMotor(Constants.Drivetrain.PORT_RIGHTMOTOR);
    private final QuadratureEncoder leftEncoder = new QuadratureEncoder(Constants.Drivetrain.LEFTENCODER_A, Constants.Drivetrain.LEFTENCODER_B);
    private final QuadratureEncoder rightEncoder = new QuadratureEncoder(Constants.Drivetrain.RIGHTENCODER_A, Constants.Drivetrain.RIGHTENCODER_B);
    private final XRPGyro gyro = new XRPGyro();
    
    private PIDController pidLeft = new PIDController(
        Constants.Drivetrain.DriveLeftKP,
        Constants.Drivetrain.DriveLeftKI,
        Constants.Drivetrain.DriveLeftKD
    );
    
    private PIDController pidRight = new PIDController(
        Constants.Drivetrain.DriveRightKP,
        Constants.Drivetrain.DriveRightKI,
        Constants.Drivetrain.DriveRightKD
    );

    private SimpleMotorFeedforward motorFeedforward = new SimpleMotorFeedforward(
        Constants.Drivetrain.DriveKS,
        Constants.Drivetrain.DriveKV,
        Constants.Drivetrain.DriveKA
    );

    private final Distance wheelDiameter = Millimeters.of(Constants.Drivetrain.WHEEL_DIAMETER_MM);
    private final Distance wheelCircumference = wheelDiameter.times(Math.PI);
    private final double encCountsPerRotation = Constants.Drivetrain.ENC_COUNTS_PER_ROTATION;
    private final LinearVelocity maxSpeed = MetersPerSecond.of(Constants.Drivetrain.MAX_SPEED_MPS);
    private final Distance trackWidth = Millimeters.of(Constants.Drivetrain.TRACK_WIDTH_MM);

    private final DifferentialDrive xrpDrive = new DifferentialDrive(motorLeft::setThrottle, motorRight::setThrottle);
    private final DifferentialDriveOdometry odometry;
    private final DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(trackWidth);

    private final Field2d field2d;

    private final Timer timer = new Timer();

    private boolean odomReset = false;

    private Voltage currentVoltage = Volts.of(0.0);

    // TODO: CLEAN UP CODE

    // unicycle controller for following trajectories (updated with help from Gemini).
    // The XRP is not as precise as a normal frc bot, so this has 15cm tolerances for
    // translation and 0.1 radian tolerances for rotation so that it won't aggressively
    // overcorrect if it goes slightly off course. This also reduces the max correction
    // speed so that it is less jerky and unpredictable if it does go outside of tolerances.
    private final LTVUnicycleController controller = new LTVUnicycleController(
        VecBuilder.fill(0.15, 0.15, 0.1), // qelems: x (m), y (m), heading (rad) tolerances
        VecBuilder.fill(0.25, 0.5),       // relems: max linear (m/s) & angular (rad/s) correction
        0.02
    );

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
        driveWithWheelVelocities(wheelVelocities);
    }

    private void driveWithWheelVelocities(DifferentialDriveWheelVelocities wheelVels) {
        double leftTgt = wheelVels.left;
        double rightTgt = wheelVels.right;

        double leftFeedforward = motorFeedforward.calculate(leftTgt);
        double rightFeedforward = motorFeedforward.calculate(rightTgt);

        double leftPID = pidLeft.calculate(leftEncoder.getRate(), leftTgt);
        double rightPID = pidRight.calculate(rightEncoder.getRate(), rightTgt);

        xrpDrive.tankDrive(
            (leftFeedforward + leftPID)/RobotController.getBatteryVoltage(), 
            (rightFeedforward + rightPID)/RobotController.getBatteryVoltage(),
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

    public Command voltDriveSecs(Voltage volts, Time duration) {
        return run(coroutine -> {
            Time startTime = Seconds.of(timer.get());
            Time elapsedTime = Seconds.of(timer.get()).minus(startTime);
            while (elapsedTime.lt(duration)) {
                voltageDrive(volts);
                coroutine.yield();
            }
            voltageDrive(Volts.of(0.0));
        }).named("Voltage Drive (seconds)");
    }

    public Command velDriveSecs(LinearVelocity vel, Time duration) {
        return run(coroutine -> {
            Time startTime = Seconds.of(timer.get());
            Time elapsedTime = Seconds.of(timer.get()).minus(startTime);
            double mps = vel.in(MetersPerSecond);
            DifferentialDriveWheelVelocities wheelVels = new DifferentialDriveWheelVelocities(mps, mps);
            while (elapsedTime.lt(duration)) {
                elapsedTime = Seconds.of(timer.get()).minus(startTime);
                driveWithWheelVelocities(wheelVels);
                coroutine.yield();
            }
            voltageDrive(Volts.of(0.0));
        }).named("Velocity Drive (seconds)");
    }
    // STUFF FOR MANUAL TUNING
    public Command voltageRamp(Voltage voltStepPerSecond, Time duration) {
        return run(coroutine -> {
            Time startTime = Seconds.of(timer.get());
            Time elapsedTime = Seconds.of(timer.get()).minus(startTime);
            
            while (elapsedTime.lt(duration)) {
                elapsedTime = Seconds.of(timer.get()).minus(startTime);
                currentVoltage = Volts.of(
                    voltStepPerSecond.in(Volts) * elapsedTime.in(Seconds)
                );
                voltageDrive(currentVoltage);
                coroutine.yield();
            }

            currentVoltage = Volts.of(0.0);
            voltageDrive(Volts.of(0.0));
        }).named("Voltage Ramp");
    }

    private void voltageDrive(Voltage volts) {
        motorLeft.setVoltage(volts);
        motorRight.setVoltage(volts);
    }

    public double getMotorTargetVoltageDouble() {
        return currentVoltage.in(Volts);
    }

    public double getVelocityMps() {
        // average
        return (leftEncoder.getRate() + rightEncoder.getRate())/2;
    }

    // BELOW THIS COMMENT INCLUDES STUFF FOR SYSID:
    private void logMotors(SysIdRoutineLog log) {
        double motorLeftVoltage = RobotController.getBatteryVoltage() * motorLeft.getThrottle();
        double motorRightVoltage = -RobotController.getBatteryVoltage() * motorRight.getThrottle();
        log.motor("drive-left")
            .voltage(Volts.of(motorLeftVoltage)) 
            .linearPosition(Meters.of(leftEncoder.getDistance()))
            .linearVelocity(MetersPerSecond.of(leftEncoder.getRate()));

        log.motor("drive-right")
            .voltage(Volts.of(motorRightVoltage))
            .linearPosition(Meters.of(rightEncoder.getDistance()))
            .linearVelocity(MetersPerSecond.of(rightEncoder.getRate()));
    }

    private SysIdRoutine sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(0.5).per(Second),
            Volts.of(3.0),
            Seconds.of(8.0),
            null
        ),
        new SysIdRoutine.SysIdMechanism(this::voltageDrive, this::logMotors, this)
    );

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
    }
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
    }
}
