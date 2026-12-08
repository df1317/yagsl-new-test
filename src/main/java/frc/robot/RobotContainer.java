package frc.robot;

import static edu.wpi.first.units.Units.RPM;

import java.io.File;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.subsystems.SwerveDriveSubsystem;
import frc.robot.util.FieldZones;
import frc.robot.util.TunableBoolean;
import frc.robot.util.TunableTable;
import yams.mechanisms.swerve.utility.SwerveInputStream;

public class RobotContainer {

  // HID
  private final CommandXboxController driverXbox = new CommandXboxController(0);
  // Subsystems
  private final SwerveDriveSubsystem drivebase = Constants.ENABLE_SWERVE
      ? new SwerveDriveSubsystem()
      : null;
  private final SwerveInputStream driveAngularVelocity;

  public boolean robotRelative = false;

  public RobotContainer() {
    if (drivebase != null) {

      driveAngularVelocity = SwerveInputStream
          .of(drivebase.getSwerveDrive(), () -> driverXbox.getLeftY() * -1,
              () -> driverXbox.getLeftX() * -1)
          .withControllerRotationAxis(() -> driverXbox.getRightX() * -1)
          // .aimWhile(driverXbox.y())       
          .deadband(DrivebaseConstants.JOYSTICK_DEADBAND)
          .withAllianceRelativeControl();

        driveAngularVelocity.setTranslationAxisScale(DrivebaseConstants.TRANSLATION_SCALE);

    } else {
      driveAngularVelocity = null;
    }

    configureBindings();
    DriverStation.silenceJoystickConnectionWarning(true);
  }

  private void configureBindings() {

    // ===== Driver Controls (Xbox port 0) =====
    if (drivebase != null) {
      drivebase.setDefaultCommand(
          drivebase.driveFieldRelative(driveAngularVelocity));

      // driverXbox.a().onTrue(Commands.runOnce(drivebase::zeroGyro));
      // driverXbox.x().whileTrue(Commands.run(() -> drivebase.lock()));

      driverXbox.rightBumper().onTrue(Commands.runOnce(() -> robotRelative = !robotRelative));
    }
  }
}
