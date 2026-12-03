package first.robot.subsystems;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.xrp.XRPServo;

public class Arm implements Mechanism {
    private final XRPServo armServo = new XRPServo(4);
    public Arm() {
    }

    public Command setArmAngle(double angle) {
        return run(coroutine -> {
            armServo.setAngle(angle);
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

    public Command incrementDegreesRepeat(double degreesUp, double degreesDown) {
        return runRepeatedly(() -> {
            if (armServo.getAngle() <= 135 && armServo.getAngle() >= 0 )
            armServo.setAngle(armServo.getAngle() + degreesUp - degreesDown);
        }).named("Increment Arm");
    }
}
