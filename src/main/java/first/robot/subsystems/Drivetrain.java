package first.robot.subsystems;

import static org.wpilib.units.Units.*;

import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.math.kinematics.DifferentialDriveOdometry;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.xrp.XRPGyro;
import org.wpilib.xrp.XRPMotor;
import org.wpilib.smartdashboard.Field2d;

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
    private final Distance trackWidth = Millimeters.of(Constants.Drivetrain.TRACK_WIDTH_MM);
    private final Timer timer = new Timer();
    private final Field2d field2d;

    // WE SHOULDN'T NEED THESE ANYMORE
    // private final double kP = Constants.Drivetrain.DRIVE_KP;
    // private double heading = 0.0;
    // private double headingErrorAllowance = Constants.Drivetrain.HEADING_ERROR_ALLOWANCE_DRIVE;
    // private double headingErrorAllowanceTurn = Constants.Drivetrain.HEADING_ERROR_ALLOWANCE_TURN;

    private final DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(trackWidth);

    // TODO: FIX ROBOT POSE JUMP UPON UPDATING ODOMETRY AFTER FIRST TIME
    // TODO: CLEAN UP CODE, GETTING A BIT DISCOMBOBULATED NOW THAT WE ARE ADDING ODOMETRY/POSE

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
        resetOdometry(Pose2d.ZERO);
    }

    public void periodic() {
        odometry.update(gyro.getRotation2d(), leftEncoder.getDistance(), rightEncoder.getDistance());
        field2d.setRobotPose(odometry.getPose());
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


    // OLD COMMAND-BASED AUTO!!!! WE WILL NOT BE USING THIS ANYMORE AND IT WILL PROBABLY BREAK ITSELF AND BREAK THINGS

    // public Command resetAllHeading() {
    //     return run(coroutine -> {
    //         heading = 0.0;
    //         gyro.reset();
    //     }).named("Reset Heading");
    // }

    // private double normalizeAngle(double angle) {
    //     // per suggestion of copilot, so that the robot doesn't spin excessively just to turn to a certain heading
    //     while (angle > 180.0) angle -= 360.0;
    //     while (angle < -180.0) angle += 360.0;
    //     return angle;
    // }

    // private double headingError() {
    //     return normalizeAngle(heading - gyro.getAngle());
    // }

    // private double headingAdjustment() {
    //     double error = headingError();

    //     if (Math.abs(error) <= headingErrorAllowance) {
    //         return 0.0;
    //     }

    //     return kP * error;
    // }
    
    // public Command driveDistance(Distance distance, double power) {
    //     return run(coroutine -> {
    //         leftEncoder.reset();
    //         rightEncoder.reset();
    //         Distance avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
    //         while (avgDist.lt(distance)) {
    //             avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
    //             double correction = headingAdjustment();
    //             xrpDrive.tankDrive(power - correction, power + correction);
    //             coroutine.yield();
    //         }
    //     }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
    //     .named("Drive (Distance)");
    // }

    // public Command driveTime(double time, double power) {
    //     return run(coroutine -> {
    //         timer.reset();
    //         timer.restart();
    //         while (timer.get() < time) {
    //             double error = -gyro.getRate();
    //             xrpDrive.tankDrive(power + kP * error, power - kP * error);
    //             coroutine.yield();
    //         }
    //     }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
    //     .named("Drive (Time)");
    // }

    // public Command turnDegrees(Angle angle, double power) {
    //     double angleConverted = angle.in(org.wpilib.units.Units.Degrees);
    //     return run(coroutine -> {
    //         heading = normalizeAngle(heading + angleConverted);
    //         double error = headingError();
    //         while (Math.abs(error) > headingErrorAllowanceTurn) {
    //             xrpDrive.arcadeDrive(0.0, Math.signum(error) * power);
    //             coroutine.yield();
    //             error = headingError();
    //         }
    //     }).whenExited(() -> xrpDrive.arcadeDrive(0.0, 0.0))
    //     .named("Turn (Degrees)");
    // }
}
