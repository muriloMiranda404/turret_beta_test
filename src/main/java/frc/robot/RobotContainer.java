package frc.robot;

import java.io.File;

import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.TurretSubsystem;

public class RobotContainer{
  SwerveSubsystem swerveSubsystem = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve"));
  TurretSubsystem turretSubsystem = new TurretSubsystem(swerveSubsystem::getPose2d, swerveSubsystem::getChassiSpeed);

  XboxController controller = new XboxController(0);
  public RobotContainer(){

    swerveSubsystem.setDefaultCommand(swerveSubsystem.driveCommand(
      () -> controller.getLeftY(), 
      () -> controller.getLeftX(), 
      () -> controller.getRightX(), 
      true));
  }

  private void configureBindings(){}

  public Command getAutonomousCommand(){
    return Commands.none();
  }
}