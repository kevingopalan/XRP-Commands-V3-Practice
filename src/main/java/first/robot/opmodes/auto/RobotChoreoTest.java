package first.robot.opmodes.auto;

import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import org.wpilib.command3.button.RobotModeTriggers;

import choreo.commands3.AutoFactory;
import first.robot.Robot;

@Autonomous(name = "Robot Choreo Test")
public class RobotChoreoTest implements OpMode {
    private final Command autoCommand;
    public RobotChoreoTest(Robot robot) {
        AutoFactory factory = robot.autoFactory;

        // Build a simple Commands v3 coroutine: reset odometry, then follow the path
        this.autoCommand = Command.noRequirements(coroutine -> {
                coroutine.await(factory.resetOdometry("NewPath"));
                coroutine.await(factory.trajectoryCmd("NewPath"));
            }).named("Robot Choreo Test");
        RobotModeTriggers.autonomous().onTrue(autoCommand);
    }
}
