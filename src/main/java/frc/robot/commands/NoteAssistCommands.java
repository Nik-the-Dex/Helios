package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.vision.Vision;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class NoteAssistCommands {
  private static final double DEADBAND = 0.1;

  private NoteAssistCommands() {}

  /**
   * Auto-tracks and intakes a note until the IR beam-break sensor triggers, then briefly rumbles
   * the driver controller to confirm pickup.
   */
  public static Command autoIntakeNote(
      Drive drive,
      Intake intake,
      Vision vision,
      CommandXboxController controller,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    @SuppressWarnings("resource")
    PIDController turnPID = new PIDController(0.11, 0.0, 0.006);

    Command assistDrive =
        Commands.run(
                () -> {
                  boolean locked = vision.hasNoteTarget();
                  Logger.recordOutput("DriverAssist/NoteLocked", locked);

                  if (locked) {
                    double rotSpeed = turnPID.calculate(vision.getCorrectedTxDegrees(), 0.0);
                    double dist = Math.abs(vision.getNoteDistanceMeters());
                    double forwardSpeed = MathUtil.clamp(dist * 1.6, 0.9, 2.4);
                    drive.runVelocity(new ChassisSpeeds(forwardSpeed, 0.0, rotSpeed));
                  } else {
                    double linearMagnitude =
                        MathUtil.applyDeadband(
                            Math.hypot(xSupplier.getAsDouble(), ySupplier.getAsDouble()), DEADBAND);
                    Rotation2d linearDirection =
                        new Rotation2d(
                            Math.atan2(ySupplier.getAsDouble(), xSupplier.getAsDouble()));
                    linearMagnitude = linearMagnitude * linearMagnitude;
                    Translation2d linearVelocity =
                        new Pose2d(new Translation2d(), linearDirection)
                            .transformBy(new Transform2d(linearMagnitude, 0.0, new Rotation2d()))
                            .getTranslation();

                    double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);
                    omega = Math.copySign(omega * omega, omega);

                    drive.runVelocity(
                        ChassisSpeeds.fromFieldRelativeSpeeds(
                            linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                            linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                            omega * drive.getMaxAngularSpeedRadPerSec(),
                            drive.getRotation()));
                  }
                },
                drive)
            .finallyDo(
                () -> {
                  Logger.recordOutput("DriverAssist/NoteLocked", false);
                  drive.stop();
                });

    // Race group stops both driving and intake the instant the IR beam-break detects the note
    Command seekAndGrab =
        Commands.race(intake.intakeCommand(), assistDrive)
            .andThen(
                Commands.runEnd(
                        () -> controller.getHID().setRumble(RumbleType.kBothRumble, 0.7),
                        () -> controller.getHID().setRumble(RumbleType.kBothRumble, 0.0))
                    .withTimeout(0.25)
                    .onlyIf(intake::hasNote));

    return seekAndGrab.withName("AutoIntakeNote");
  }
}
