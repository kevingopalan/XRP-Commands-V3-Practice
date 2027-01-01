package first.robot.opmodes.util;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

import first.robot.Robot;

@Utility (name = "SysID Tuning")
public class SysIdTuning implements OpMode {
    private final CommandGamepad controller = new CommandGamepad(0);
    public SysIdTuning(Robot robot) {
        controller.dpadUp().whileTrue(robot.drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
        controller.dpadDown().whileTrue(robot.drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
        controller.dpadRight().whileTrue(robot.drivetrain.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
        controller.dpadLeft().whileTrue(robot.drivetrain.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
    }
}
