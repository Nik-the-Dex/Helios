package frc.robot.subsystems.intake;

import static frc.robot.Constants.IntakeConstants.*;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final Alert disconnectedAlert =
      new Alert("Disconnected intake NEO motor.", AlertType.kError);

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
    disconnectedAlert.set(!inputs.connected);
  }

  public void run(double percent) {
    io.setPercentOutput(percent);
  }

  public void stop() {
    io.setPercentOutput(0.0);
  }

  @AutoLogOutput(key = "Intake/HasNote")
  public boolean hasNote() {
    return inputs.hasNote;
  }

  /** Spins intake inward until canceled OR until the IR beam-break sensor detects a note. */
  public Command intakeCommand() {
    return runEnd(() -> run(kIntakePercent), this::stop)
        .until(this::hasNote)
        .withName("IntakeNote");
  }

  /** Spins intake inward ignoring the beam-break sensor (manual override). */
  public Command forceIntakeCommand() {
    return runEnd(() -> run(kIntakePercent), this::stop).withName("ForceIntakeNote");
  }

  /** Ejects note outward until canceled. */
  public Command ejectCommand() {
    return runEnd(() -> run(-kIntakePercent), this::stop).withName("EjectNote");
  }
}
