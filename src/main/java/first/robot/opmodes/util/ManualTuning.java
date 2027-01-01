package first.robot.opmodes.util;

import static org.wpilib.units.Units.*;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

import first.robot.Robot;

@Utility (name = "Manual Tuning")
public class ManualTuning implements OpMode {
    private final CommandGamepad controller = new CommandGamepad(0); 
    public ManualTuning(Robot robot) {
        controller.dpadUp().whileTrue(robot.drivetrain.voltageRamp(Volts.of(0.5), Seconds.of(8.0)));
        controller.dpadRight().whileTrue(robot.drivetrain.voltDriveSecs(Volts.of(3.5), Seconds.of(3.0)));
    }
}
