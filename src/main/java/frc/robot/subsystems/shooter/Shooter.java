package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged shooterIOInputs = new ShooterIOInputsAutoLogged();

  private ShooterState goalState = ShooterState.STOPPED;

  private double IDLE_RPS = 3;
  private double SHOOTING_RPS = 60;

  private final SysIdRoutine sysIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, null, null, (state) -> Logger.recordOutput("SysIdTestState", state.toString())),
          new SysIdRoutine.Mechanism((voltage) -> this.setVoltage(voltage.in(Volts)), null, this));

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(shooterIOInputs);
    Logger.processInputs("Subsystems/Shooter", shooterIOInputs);

    if (DriverStation.isDisabled()) {
      io.stop();
      goalState = ShooterState.STOPPED;
    }

    switch (goalState) {
      case SHOOTING:
        io.setRPS(SHOOTING_RPS);
      case IDLE:
        io.setRPS(IDLE_RPS);
      case STOPPED:
        io.stop();
    }

    Logger.recordOutput("Subsystems/Shooter/Shooter State", goalState);
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> sysIdRoutine.quasistatic(direction));
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> sysIdRoutine.dynamic(direction));
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public void setGoal(ShooterState newGoal) {
    goalState = newGoal;
  }

  public enum ShooterState {
    SHOOTING,
    IDLE,
    STOPPED
  }
}
