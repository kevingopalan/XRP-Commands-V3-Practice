// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.Timer;

import choreo.commands3.AutoFactory;
import first.robot.subsystems.Arm;
import first.robot.subsystems.Drivetrain;

@Logged
public class Robot extends OpModeRobot {
  public final Drivetrain drivetrain = new Drivetrain();
  public final Arm arm = new Arm();
  // public final AutoFactory autoFactory;
  private final Timer timer = new Timer();
  public Robot() {
    // NOT IMPLEMENTED!!!!!!!!
    // autoFactory = new AutoFactory(
    //     drivetrain::getPose, // A function that returns the current robot pose
    //     drivetrain::resetOdometry, // A function that resets the current robot pose to the provided Pose2d
    //     drivetrain::followTrajectory, // The drive trajectory follower 
    //     true, // If alliance flipping should be enabled 
    //     drivetrain // The drive Mechanism
    //   );
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    Epilogue.update(this);
  }
}
