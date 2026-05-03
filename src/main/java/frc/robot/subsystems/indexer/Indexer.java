package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Indexer extends SubsystemBase {
  private final IndexerIO io;
  private final IndexerIOInputsAutoLogged indexerIOInputs = new IndexerIOInputsAutoLogged();

  private final double INDEX_VOLTAGE = 3.0;

  private IndexerState goalState = IndexerState.STOPPED;

  public Indexer(IndexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(indexerIOInputs);
    Logger.processInputs("Subsystems/Indexer", indexerIOInputs);
    switch (goalState) {
      case INDEXING:
        io.setVoltage(INDEX_VOLTAGE);
        break;
      case STOPPED:
        io.stop();
        break;
    }

    Logger.recordOutput("Subsystems/Indexer/Indexer State", goalState);
  }

  public void setGoal(IndexerState newGoal) {
    goalState = newGoal;
  }

  public enum IndexerState {
    INDEXING,
    STOPPED
  }
}
