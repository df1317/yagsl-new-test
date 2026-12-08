package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meter;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.util.FieldZones.HUB_POSE_RED;

import java.io.File;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;

import com.reduxrobotics.sensors.canandgyro.Canandgyro;

import dev.doglog.DogLog;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.LinearVelocityUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.Constants;
import frc.robot.util.FieldZones;
import frc.robot.util.RobotLog;
import yams.mechanisms.swerve.utility.SwerveInputStream;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.mechanisms.config.SwerveDriveConfig;
import yams.mechanisms.config.SwerveModuleConfig;
import yams.mechanisms.swerve.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
/* 
public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;
  // private final SwerveModuleConfig modCfg;
  private final SwerveDriveConfig mainCfg;

  private final Canandgyro canandgyro;

  private final SlewRateLimiter xSlew = new SlewRateLimiter(Constants.MAX_ACCELERATION);
  private final SlewRateLimiter ySlew = new SlewRateLimiter(Constants.MAX_ACCELERATION);
  private final SlewRateLimiter angularSlew = new SlewRateLimiter(Constants.MAX_ANGULAR_ACCELERATION);

  public SwerveSubsystem(File directory) {
    canandgyro = new Canandgyro(63);
    SwerveDriveTelemetry.verbosity = Constants.SwerveTelemetryVerbosity;
    var x = new SmartMotorControllerConfig(this).withFeedbackSynchronizationThreshold(Angle.ofBaseUnits(0.1, Radians));
    // modCfg = new SwerveModuleConfig().withCosineCompensation(true);
    mainCfg = new SwerveDriveConfig(this)
      .withStartingPose(new Pose2d(new Translation2d(Meter.of(1), Meter.of(4)), Rotation2d.fromDegrees(0)))
      .withMaximumChassisSpeed(LinearVelocity.ofBaseUnits(Constants.MAX_SPEED, MetersPerSecond), AngularVelocity.ofBaseUnits(Constants.MAX_ANGULAR_SPEED, RadiansPerSecond))
      .withGyroAngularVelocityScaleFactor(0.1)
      .withGyro(canandgyro::getRotation3d);

    try {
      SwerveParser.parse(directory);
      swerveDrive = SwerveParser.createSwerveDrive(mainCfg);
    } catch (Exception e) {
      throw RobotLog.fatal("Swerve/Init", "Swerve init failed",
          "Failed to create SwerveDrive from config directory", e);
    }
    // this.replaceSwerveModuleFeedforward(DrivebaseConstants.DRIVE_KS, DrivebaseConstants.DRIVE_KV,
    // DrivebaseConstants.DRIVE_KA);

    // swerveDrive.setMaximumAllowableSpeeds(Constants.MAX_SPEED, Constants.MAX_ANGULAR_SPEED);

    // TODO: now need to be applied manually swerveDrive.swerveController.addSlewRateLimiters(
    //    );

    // swerveDrive.setHeadingCorrection(true);
    //maybe no equivalent in new API (but on by default) swerveDrive.setCosineCompensator(true);
    // swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
    // swerveDrive.setModuleEncoderAutoSynchronize(false, 1);
    //TODO: no equivalent in new API :( swerveDrive.setMotorIdleMode(true);
    //TODO: maybe no equivalent in new API Arrays.stream(swerveDrive.getModules()).forEach(m -> m.setAntiJitter(true));

    //TODO: find in new API swerveDrive.stopOdometryThread();
    SmartDashboard.putData("Field", swerveDrive.getField2d());
  }

  @Override
  public void periodic() {
    //TODO: find in new API swerveDrive.updateOdometry();
    
    //TODO: find in new API swerveDrive.field.setRobotPose(swerveDrive.getPose());
    DogLog.forceNt.log("currentPose", swerveDrive.getPose());

    FieldZones.Zone currentZone = FieldZones.getZone(getPose());
    DogLog.forceNt.log("Field/Zone", currentZone.name());
    DogLog.log("Field/DistanceToZoneBoundary",
        FieldZones.getDistanceToNearestZoneBoundary(getPose()));
  }

  @Override
  public void simulationPeriodic() {
  }

  public Command driveToDistanceCommand(double distanceInMeters, double speedInMetersPerSecond) {
    return new Command() {
      private Translation2d startTranslation;

      @Override
      public void initialize() {
        startTranslation = swerveDrive.getPose().getTranslation();
      }

      @Override
      public void execute() {
        driveFieldOriented(() -> new ChassisSpeeds(speedInMetersPerSecond, 0, 0));
      }

      @Override
      public boolean isFinished() {
        return (swerveDrive.getPose().getTranslation()
            .getDistance(startTranslation) > distanceInMeters);
      }
    };
  }

  //TODO: following commands don't work because of incorrect params to new drive method and we can't get the swerve controller anymore :(
  // public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY,
  //     DoubleSupplier angularRotationX) {
  //   return run(() -> {
  //     swerveDrive.drive(
  //         new Translation2d(
  //             translationX.getAsDouble() * swerveDrive.getConfig().getMaximumChassisLinearVelocity().get().magnitude(),
  //             translationY.getAsDouble() * swerveDrive.getConfig().getMaximumChassisLinearVelocity().get().magnitude()).times(0.8),
  //         Math.pow(angularRotationX.getAsDouble(), 3)
  //             * swerveDrive.getConfig().getMaximumChassisAngularVelocity().get().magnitude(),
  //         true, false);
  //   });
  // }

  // public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY,
  //     DoubleSupplier headingX, DoubleSupplier headingY) {
  //   return run(() -> {
  //     Translation2d scaledInputs = 
  //         new Translation2d(translationX.getAsDouble(), translationY.getAsDouble()).times(0.8);

  //     driveFieldOriented(swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
  //         scaledInputs.getY(), headingX.getAsDouble(), headingY.getAsDouble(),
  //         swerveDrive.getPose().getRotation().getRadians(), swerveDrive.getConfig().getMaximumChassisLinearVelocity().get().magnitude()));
  //   });
  // }


  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return swerveDrive.drive(velocity);
  }

  public Command robotDriveCommand(SwerveInputStream velocity, BooleanSupplier robotRelative) {
    return robotDriveCommand(velocity, robotRelative, UnaryOperator.identity());
  }

  public Command robotDriveCommand(SwerveInputStream velocity, BooleanSupplier robotRelative,
      UnaryOperator<ChassisSpeeds> speedModifier) {
    return run(() -> {
      Optional<Alliance> ally = DriverStation.getAlliance();

      ChassisSpeeds speeds = speedModifier.apply(velocity.get());
      DogLog.log("Swerve/Input/AngularVelocity", speeds.omegaRadiansPerSecond);
      DogLog.log("Swerve/Input/XVelocity", speeds.vxMetersPerSecond);
      DogLog.log("Swerve/Input/YVelocity", speeds.vyMetersPerSecond);
      DogLog.log("Swerve/Gyro/X", canandgyro.getRotation3d().getX());
      DogLog.log("Swerve/Gyro/Y", canandgyro.getRotation3d().getY());
      DogLog.log("Swerve/Gyro/Z", canandgyro.getRotation3d().getZ());


      if (robotRelative.getAsBoolean()) {
        // Rotate -90° so joystick forward maps to the robot's right side
        ChassisSpeeds rotated = new ChassisSpeeds(
            speeds.vyMetersPerSecond, -speeds.vxMetersPerSecond, speeds.omegaRadiansPerSecond);
        // swerveDrive.drive(() -> rotated);
        swerveDrive.setRobotRelativeChassisSpeeds(rotated
        );
      } else {
        swerveDrive.setFieldRelativeChassisSpeeds(speeds);
      }
    });
  }

  public void resetOdometry(Pose2d initialHolonomicPose) {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  @NotLogged
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setRobotRelativeChassisSpeeds(chassisSpeeds);
  }

  public void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  private boolean isRedAlliance() {
    var alliance = DriverStation.getAlliance();
    return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
  }

  public void zeroGyroWithAlliance() {
    if (isRedAlliance()) {
      zeroGyro();
      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
    } else {
      zeroGyro();
    }
  }

  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldRelativeSpeed();
  }

  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotRelativeSpeed();
  }

  public void lock() {
    swerveDrive.lockPose();
  }

  public void addFakeVisionReading() {
    swerveDrive.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(65)),
        Timer.getFPGATimestamp());
  }

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }
}
*/

public class SwerveDriveSubsystem extends SubsystemBase
{

    private final Canandgyro canandgyro;
  private final SwerveDrive drive;

  public SwerveDriveSubsystem()
  {    canandgyro = new Canandgyro(63);

    var cfg = new SwerveDriveConfig().withGyro(canandgyro::getRotation3d)
        .withStartingPose(new Pose2d(3, 3, Rotation2d.kZero))
        .withSubsystem(this)
        // Live tuning (steps 5 and 7) needs both drive-to-pose controllers.
        .withTranslationController(new PIDController(4, 0, 0))
        .withRotationController(new PIDController(3, 0, 0))
        .withTelemetry("swerve", SmartMotorControllerConfig.TelemetryVerbosity.HIGH);

    SwerveParser.parse(new File(Filesystem.getDeployDirectory(), "swerveconfig"));
    drive = SwerveParser.createSwerveDrive(cfg);
  }

  public SwerveInputStream getAngularVelocityStream(DoubleSupplier x, DoubleSupplier y,
                                                    DoubleSupplier rot)
  {
    return SwerveInputStream.of(drive, x, y, rot);
  }

  /** Drive with a field relative SwerveInputStream. */
  public Command driveFieldRelative(SwerveInputStream stream)
  {
    return run(() -> drive.setFieldRelativeChassisSpeeds(stream.get())).withName("Drive Field Relative");
  }

  @Override
  public void periodic()
  {
    drive.updateTelemetry();
  }

  @Override
  public void simulationPeriodic()
  {
    drive.simIterate();
  }

  public SwerveDrive getSwerveDrive() {
    return drive;
  }
}