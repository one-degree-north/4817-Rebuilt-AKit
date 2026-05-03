package frc.robot.subsystems.roller;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged rollerIOInputs = new RollerIOInputsAutoLogged();

  private final double ROLL_VOLTAGE = 3.0;

  private RollerState goalState = RollerState.STOPPED;

  public Roller(RollerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(rollerIOInputs);
    switch (goalState) {
      case ROLLING:
        io.setVoltage(ROLL_VOLTAGE);
        break;
      case STOPPED:
        io.stop();
        break;
    }
  }

  public void setGoal(RollerState newGoal) {
    goalState = newGoal;
  }

  public enum RollerState {
    ROLLING,
    STOPPED
  }
}
