package frc.robot.subsystems;

import java.io.File;
import java.util.function.DoubleSupplier;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import swervelib.SwerveDrive;
import swervelib.SwerveModule;
import swervelib.parser.SwerveParser;

public class SwerveSubsystem extends SubsystemBase{
    
    private final SwerveDrive swerveDrive;
    private final Pigeon2 pigeon2;
    private SwerveModuleState[] states;
    private SwerveModule[] modules;

    public SwerveSubsystem(File file){
        try{
            swerveDrive = new SwerveParser(file).createSwerveDrive(2.0, new Pose2d(3.496, 4.054, Rotation2d.kZero));
            pigeon2 = new Pigeon2(9);
            resetOdometry(new Pose2d(3.496, 4.054, Rotation2d.kZero));
        } catch(Exception e){
            throw new IllegalAccessError(e.getLocalizedMessage());
        }
    }

    public Pose2d getPose2d(){
        return swerveDrive.getPose();
    }

    public void resetOdometry(Pose2d pose2d){
        swerveDrive.resetOdometry(pose2d);
    }

    public ChassisSpeeds getChassiSpeed(){
        return swerveDrive.getRobotVelocity();
    }

    @Override
    public void periodic() {
       
    }

  public Command driveCommand(DoubleSupplier X, DoubleSupplier Y, DoubleSupplier omega, boolean fieldOriented) {
    return run(
        () -> {
          double Xcontroller = Math.pow(X.getAsDouble(), 3);
          double Ycontroller = Math.pow(Y.getAsDouble(), 3);
          double rotation = omega.getAsDouble();
          double td = 0.02;

          ChassisSpeeds speeds =
              fieldOriented
                  ? ChassisSpeeds.fromFieldRelativeSpeeds(
                      Xcontroller * swerveDrive.getMaximumChassisVelocity(),
                      Ycontroller * swerveDrive.getMaximumChassisVelocity(),
                      rotation * swerveDrive.getMaximumChassisAngularVelocity(),
                      pigeon2.getRotation2d()
                      )
                    : new ChassisSpeeds(
                      Xcontroller * swerveDrive.getMaximumChassisVelocity(),
                      Ycontroller * swerveDrive.getMaximumChassisVelocity(),
                      rotation * swerveDrive.getMaximumChassisAngularVelocity()
                      );

          ChassisSpeeds discretize = ChassisSpeeds.discretize(speeds, td);
          states = swerveDrive.kinematics.toSwerveModuleStates(discretize);
          SwerveDriveKinematics.desaturateWheelSpeeds(states, 2.0);
          modules = swerveDrive.getModules();

          for (int i = 0; i < states.length; i++) {
            modules[i].setDesiredState(states[i], true, true);
          }
        });
  }
}
