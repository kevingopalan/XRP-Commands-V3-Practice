package first.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

import choreo.commands3.AutoFactory;
import first.robot.Robot;

@Autonomous(name = "Robot Choreo Test")
public class RobotChoreoTest extends PeriodicOpMode {
    private final Command autoCommand;
    public RobotChoreoTest(Robot robot) {
        // AutoFactory factory = robot.autoFactory;

        // Build a simple Commands v3 coroutine: reset odometry, then follow the path
        this.autoCommand = Command.noRequirements(coroutine -> {
                // coroutine.await(factory.resetOdometry("testing"));
                // coroutine.await(factory.trajectoryCmd("testing"));
            })
            .named("Robot Choreo Test");
    }

    @Override
    public void start() {

    }
    
    @Override
    public void periodic() {
        
    }

    @Override
    public void end() {
        
    }
}
