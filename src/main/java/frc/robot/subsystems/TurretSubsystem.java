package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import static frc.robot.subsystems.FieldConsts.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class TurretSubsystem extends SubsystemBase{
    
    private final SparkMax turnTurret;
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> chassiSupplier;
    private final PIDController controller = new PIDController(0.1, 0, 0);
    private final Pigeon2 pigeon = new Pigeon2(9);

    private final SparkMaxConfig config = new SparkMaxConfig();

    Translation3d currentTarget = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
        ? HUB_RED
        : HUB_BLUE;
    TurretGoal goal = TurretGoal.OFF;

    public TurretSubsystem(Supplier<Pose2d> poseSupplier, Supplier<ChassisSpeeds> chassiSupplier){
        this.chassiSupplier = chassiSupplier;
        this.poseSupplier = poseSupplier;
        this.turnTurret = new SparkMax(13, SparkMax.MotorType.kBrushless);
        config.smartCurrentLimit(20)
        .idleMode(IdleMode.kBrake)
        .encoder.positionConversionFactor(1/66.8);

        turnTurret.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        turnTurret.getEncoder().setPosition(0);
    }

    @Override
    public void periodic() {
        turretTrackPose(new Pose2d(4.621, 4.041, Rotation2d.kZero));
    }

    public void turretTrackPose(Pose2d target) {
    // Get robot pose with turret offset
    Pose2d robotPose = poseSupplier.get();
    // Apply turret offset to robot pose
    Transform2d turretOffset = 
      new Transform2d(
        Units.inchesToMeters(0),
        Units.inchesToMeters(8),
        new Rotation2d());
    Pose2d turretPose = robotPose.plus(turretOffset);
    
    // Calculate vector to target
    double dY = target.getY() - turretPose.getY();
    double dX = target.getX() - turretPose.getX();
    
    // Calculate field-relative angle to target
    Rotation2d fieldRelativeAngle = Rotation2d.fromRadians(Math.atan2(dY, dX));

    System.out.println("atual: " + turnTurret.getEncoder().getPosition());
    System.out.println("target: " + controller.getSetpoint());
    System.out.println("giroscópio " + pigeon.getYaw().getValueAsDouble());

    Rotation2d robotRelativeAngle = fieldRelativeAngle.minus(robotPose.getRotation());

    // Command turret
    this.setPivotPosition(robotRelativeAngle.getDegrees());
  }
    public void setPivotPosition(double position) {
    // double moddedPosition = MathUtil.inputModulus(position, -3, 3);
    double moddedPosition = MathUtil.inputModulus(position, -3, 3);
    turnTurret.set(controller.calculate(turnTurret.getEncoder().getPosition(), moddedPosition));
  }

    // private void calculateShot(Pose2d robotPose) {
    //     ChassisSpeeds fieldSpeeds = chassiSupplier.get();

    //     ShotData calculatedShot;
    //     if (Robot.isReal()) {
    //         calculatedShot = TurretCalculator.iterativeMovingShotFromMap(
    //                 robotPose, fieldSpeeds, currentTarget, LOOKAHEAD_ITERATIONS);
    //     } else {
    //         calculatedShot = TurretCalculator.iterativeMovingShotFromFunnelClearance(
    //                 robotPose, fieldSpeeds, currentTarget, LOOKAHEAD_ITERATIONS);
    //     }

    //     Angle azimuthAngle =
    //             TurretCalculator.calculateAzimuthAngle(robotPose, calculatedShot.target(), Rotations.of(turnTurret.getEncoder().getPosition() / 66.8));

    //     controller.setSetpoint(2);
    //     Voltage output = Volts.of(controller.calculate(turnTurret.getEncoder().getPosition()));

    //     System.out.println("setpoint: " + controller.getSetpoint());
    //     System.out.println("turret: " + turnTurret.getEncoder().getPosition());
    //     System.out.println("\noutput: " + output);

    //     turnTurret.setVoltage(output);
    // }

    public enum TurretGoal{
        SCORING,
        OFF
    }
}
