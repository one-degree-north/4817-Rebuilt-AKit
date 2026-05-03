package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged intakeIOInputs = new IntakeIOInputsAutoLogged();

  private final double FRONT_INTAKE_VOLTAGE = 4.0;
  private final double BACK_INTAKE_VOLTAGE = 3.0;
  private final double IDLE_VOLTAGE = 0;

  private IntakeState goalState = IntakeState.STOPPED;

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(intakeIOInputs);
    Logger.processInputs("Subsytems/Intake", intakeIOInputs);

    if (DriverStation.isDisabled()) {
      io.stop();
      goalState = IntakeState.STOPPED;
    }

    switch (goalState) {
      case INTAKE:
        io.setFrontMotorVoltage(FRONT_INTAKE_VOLTAGE);
        io.setBackMotorVoltage(BACK_INTAKE_VOLTAGE);
      case IDLE:
        io.setFrontMotorVoltage(IDLE_VOLTAGE);
        io.setBackMotorVoltage(IDLE_VOLTAGE);
      case STOPPED:
        io.stop();
    }

    Logger.recordOutput("Subsystems/Intake/Intake State", goalState);
  }

  public void setGoal(IntakeState newGoal) {
    goalState = newGoal;
  }

  public enum IntakeState {
    INTAKE,
    IDLE,
    STOPPED
  }
}
