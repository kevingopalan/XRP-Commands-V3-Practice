package first.robot.subsystems;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.xrp.XRPServo;
import org.wpilib.telemetry.Telemetry;

import java.util.function.DoubleSupplier;

import first.robot.Constants;

public class Arm implements Mechanism {
    private final XRPServo armServo = new XRPServo(Constants.Arm.PORT_SERVO);
    private double armTargetAngle = 90;
    public Arm() {
    }

    public Command setArmAngle(double angle) {
        return run(coroutine -> {
            armTargetAngle = angle;
            armServo.setAngle(armTargetAngle);
        }).named("Set Arm Angle");
    }

    public Command allUp() {
        return run(coroutine -> {
            armServo.setAngle(Constants.Arm.MAX_ANGLE);
        }).named("Arm Up");
    }
    
    public Command allDown() {
        return run(coroutine -> {
            armServo.setAngle(Constants.Arm.MIN_ANGLE);
        }).named("Arm Down");
    }

    public Command incrementDegreesRepeat(DoubleSupplier degreesUp, DoubleSupplier degreesDown) {
        return runRepeatedly(() -> {
                armTargetAngle += degreesUp.getAsDouble() - degreesDown.getAsDouble();
                if (armTargetAngle > Constants.Arm.MAX_ANGLE) {
                    armTargetAngle = Constants.Arm.MAX_ANGLE;
                } else if (armTargetAngle < Constants.Arm.MIN_ANGLE) {
                    armTargetAngle = Constants.Arm.MIN_ANGLE;
                }
                armServo.setAngle(armTargetAngle);
        }).named("Increment Arm");
    }

    public double getArmTargetAngle() {
        return armTargetAngle;
    }

    public void setArmTargetAngle(double angle) {
        armTargetAngle = angle;
    }

    public double getArmActualAngle() {
        return armServo.getAngle();
    }
}
