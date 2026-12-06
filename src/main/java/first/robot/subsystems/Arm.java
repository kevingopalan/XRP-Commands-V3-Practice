package first.robot.subsystems;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.xrp.XRPServo;

import java.util.function.DoubleSupplier;

public class Arm implements Mechanism {
    private final XRPServo armServo = new XRPServo(4);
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
            armServo.setAngle(135);
        }).named("Arm Up");
    }
    
    public Command allDown() {
        return run(coroutine -> {
            armServo.setPosition(0);
        }).named("Arm Down");
    }

    public Command incrementDegreesRepeat(DoubleSupplier degreesUp, DoubleSupplier degreesDown) {
        return runRepeatedly(() -> {
                armTargetAngle += degreesUp.getAsDouble() - degreesDown.getAsDouble();
                if (armTargetAngle > 135) {
                    armTargetAngle = 135;
                } else if (armTargetAngle < 0) {
                    armTargetAngle = 0;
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
}
