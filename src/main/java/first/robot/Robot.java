// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

import choreo.commands3.AutoFactory;
import first.robot.subsystems.Arm;
import first.robot.subsystems.Drivetrain;

@Logged
public class Robot extends OpModeRobot {
  private final Field2d field = new Field2d();
  public final Drivetrain drivetrain = new Drivetrain(field);
  public final Arm arm = new Arm();
  public final AutoFactory autoFactory;

  public Robot() {
    autoFactory = new AutoFactory(
        drivetrain::getPose, // A function that returns the current robot pose
        drivetrain::resetOdometry, // A function that resets the current robot pose to the provided Pose2d
        drivetrain::followTrajectory, // The drive trajectory follower 
        true, // If alliance flipping should be enabled 
        drivetrain // The drive Mechanism
    );
    
    DataLogManager.start();
    // for debug purposes:
    Telemetry.log("Initial pose published", drivetrain.getPose());
  }

  @Override
  public void robotPeriodic() {
    drivetrain.periodic();
    Telemetry.log("Field", field);
    Telemetry.log("Robot Pose", drivetrain.getPose());
    Telemetry.log("Arm Target Angle", arm.getArmTargetAngle());
    Telemetry.log("Arm Actual Angle", arm.getArmActualAngle());
    Telemetry.log("Reported Voltage", RobotController.getBatteryVoltage());
    Telemetry.log("Motor Voltage Target RAMP ONLY", drivetrain.getMotorTargetVoltageDouble());
    Telemetry.log("Velocity (encoder) (mps)", drivetrain.getVelocityMps());
    Scheduler.getDefault().run();
    Epilogue.update(this);
  }
}
