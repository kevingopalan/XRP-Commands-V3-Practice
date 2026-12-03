package first.robot.opmodes;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import org.wpilib.driverstation.Gamepad;

import first.robot.subsystems.Arm;
import first.robot.subsystems.Drivetrain;

@Teleop(name = "Robot teleop")
public class RobotTeleop extends PeriodicOpMode {
    private final Drivetrain drivetrain = new Drivetrain();
    private final Arm arm = new Arm();
    private final Gamepad controller = new Gamepad(0);
    private final double armIncrement = 5.0;
    public RobotTeleop () {
        drivetrain.setDefaultCommand(
            drivetrain.arcadeDriveCmd(() -> -controller.getLeftY(),
                () -> -controller.getRightX()
            )
        );
        arm.setDefaultCommand(
            arm.incrementDegreesRepeat(() -> controller.getRightTrigger()*armIncrement, () -> controller.getLeftTrigger()*armIncrement)
        );
    }
}
