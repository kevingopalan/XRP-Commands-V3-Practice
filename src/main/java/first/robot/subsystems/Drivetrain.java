package first.robot.subsystems;

import static org.wpilib.units.Units.Millimeters;

import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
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
    private final Distance wheelDiameter = Millimeters.of(Constants.Drivetrain.WHEEL_DIAMETER_MM);
    private final Distance wheelCircumference = wheelDiameter.times(Math.PI);
    private final double encCountsPerRotation = Constants.Drivetrain.ENC_COUNTS_PER_ROTATION;
    private final Timer timer = new Timer();
    private final double kP = Constants.Drivetrain.DRIVE_KP;
    private double heading = 0.0;
    private double headingErrorAllowance = Constants.Drivetrain.HEADING_ERROR_ALLOWANCE_DRIVE;
    private double headingErrorAllowanceTurn = Constants.Drivetrain.HEADING_ERROR_ALLOWANCE_TURN;

    // TODO: REFACTOR DRIVETRAIN WITH DIifferentialDrive AND ADD ODOMETRY/POSE

    public Drivetrain() {
        motorRight.setInverted(true);
        leftEncoder.reset();
        rightEncoder.reset();
        leftEncoder.setDistancePerPulse(wheelCircumference.div(encCountsPerRotation).in(Millimeters));
        rightEncoder.setDistancePerPulse(wheelCircumference.div(encCountsPerRotation).in(Millimeters));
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

    public Command resetAllHeading() {
        return run(coroutine -> {
            heading = 0.0;
            gyro.reset();
        }).named("Reset Heading");
    }

    private double normalizeAngle(double angle) {
        // per suggestion of copilot, so that the robot doesn't spin excessively just to turn to a certain heading
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    private double headingError() {
        return normalizeAngle(heading - gyro.getAngle());
    }

    private double headingAdjustment() {
        double error = headingError();

        if (Math.abs(error) <= headingErrorAllowance) {
            return 0.0;
        }

        return kP * error;
    }
    
    public Command driveDistance(Distance distance, double power) {
        return run(coroutine -> {
            leftEncoder.reset();
            rightEncoder.reset();
            Distance avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
            while (avgDist.lt(distance)) {
                avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
                double correction = headingAdjustment();
                xrpDrive.tankDrive(power - correction, power + correction);
                coroutine.yield();
            }
        }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
        .named("Drive (Distance)");
    }

    public Command driveTime(double time, double power) {
        return run(coroutine -> {
            timer.reset();
            timer.restart();
            while (timer.get() < time) {
                double error = -gyro.getRate();
                xrpDrive.tankDrive(power + kP * error, power - kP * error);
                coroutine.yield();
            }
        }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
        .named("Drive (Time)");
    }

    public Command turnDegrees(Angle angle, double power) {
        double angleConverted = angle.in(org.wpilib.units.Units.Degrees);
        return run(coroutine -> {
            heading = normalizeAngle(heading + angleConverted);
            double error = headingError();
            while (Math.abs(error) > headingErrorAllowanceTurn) {
                xrpDrive.arcadeDrive(0.0, Math.signum(error) * power);
                coroutine.yield();
                error = headingError();
            }
        }).whenExited(() -> xrpDrive.arcadeDrive(0.0, 0.0))
        .named("Turn (Degrees)");
    }
}
