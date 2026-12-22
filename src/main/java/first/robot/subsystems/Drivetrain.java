package first.robot.subsystems;

import static org.wpilib.units.Units.Millimeters;

import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.system.Timer;
import org.wpilib.xrp.XRPGyro;
import org.wpilib.xrp.XRPMotor;
import org.wpilib.units.measure.*;

public class Drivetrain implements Mechanism {
    public final XRPMotor motorLeft = new XRPMotor(0);
    public final XRPMotor motorRight = new XRPMotor(1);
    public final QuadratureEncoder leftEncoder = new QuadratureEncoder(4, 5);
    public final QuadratureEncoder rightEncoder = new QuadratureEncoder(6, 7);
    public final XRPGyro gyro = new XRPGyro();
    private final DifferentialDrive xrpDrive = new DifferentialDrive(motorLeft::setThrottle, motorRight::setThrottle);
    private final Distance wheelDiameter = Millimeters.of(60);
    private final Distance wheelCircumference = wheelDiameter.times(Math.PI);
    private final double encCountsPerRotation = 585.0;
    private final Timer timer = new Timer();
    double kP = 1;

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
    
    public Command driveDistance(Distance distance, double power) {
        return run(coroutine -> {
            leftEncoder.reset();
            rightEncoder.reset();
            Distance avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
            while (avgDist.lt(distance)) {
                avgDist = Millimeters.of((Math.abs(leftEncoder.getDistance()) + Math.abs(rightEncoder.getDistance())) / 2);
                double error = -gyro.getRate();
                xrpDrive.tankDrive(power + kP * error, power - kP * error);
                coroutine.yield();
            }
        }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
        .named("Drive (Distance)");
    }
    public Command driveTime(double time, double power) {
        return run(coroutine -> {
            timer.reset();
            while (timer.get() < time) {
                double error = -gyro.getRate();
                xrpDrive.tankDrive(power + kP * error, power - kP * error);
                coroutine.yield();
            }
        }).whenExited(() -> xrpDrive.tankDrive(0.0, 0.0))
        .named("Drive (Time)");
    }
    public Command turnDegrees(double angle, double power) {
        return run(coroutine -> {
            gyro.reset();
            while (Math.abs(gyro.getAngle()) < Math.abs(angle)) {
                xrpDrive.arcadeDrive(0.0, Math.signum(angle) * power);
                coroutine.yield();
            }
        }).whenExited(() -> xrpDrive.arcadeDrive(0.0, 0.0))
        .named("Turn (Degrees)");
    }
}
