package first.robot.opmodes.auto;

// import static org.wpilib.units.Units.*;

// import org.wpilib.command3.Command;
// import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.Robot;

@Autonomous(name = "Robot auto")
public class RobotAuto implements OpMode {
    public RobotAuto(Robot robot) {
        // MOVING AWAY FROM PURELY COMMANDS FOR AUTO AND GOING TO PATH PLANNING. WAIT FOR REFACTOR!!!
        // final Command autoRoutine = Command.noRequirements(coroutine -> {
        //     coroutine.await(robot.drivetrain.resetAllHeading());
        //     for (int i = 0; i < 4; i++) {
        //         coroutine.await(robot.drivetrain.driveDistance(Inches.of(12), 1.0));
        //         coroutine.await(robot.drivetrain.turnDegrees(Degrees.of(90), 0.7));
        //     }
        // }).named("Auto Routine");
        // RobotModeTriggers.autonomous().onTrue(autoRoutine);
    }
}
