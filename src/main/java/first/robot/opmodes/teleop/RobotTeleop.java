package first.robot.opmodes.teleop;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import org.wpilib.driverstation.Gamepad;

import first.robot.Robot;

@Teleop(name = "Robot teleop")
public class RobotTeleop extends PeriodicOpMode {
    private final Gamepad controller = new Gamepad(0);
    private final double armIncrement = 5.0;
    public RobotTeleop (Robot robot) {
        robot.drivetrain.setDefaultCommand(
            robot.drivetrain.arcadeDriveCmd(() -> -controller.getLeftY(),
                () -> -controller.getRightX()
            )
        );
        robot.arm.setDefaultCommand(
            robot.arm.incrementDegreesRepeat(() -> controller.getRightTrigger()*armIncrement, () -> controller.getLeftTrigger()*armIncrement)
        );
    }
}
