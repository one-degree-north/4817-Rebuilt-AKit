package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class ShooterIOPhoenix6 implements ShooterIO {
  private final TalonFX master;
  private final TalonFX follower;

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final Slot0Configs controllerConfig = new Slot0Configs();

  private double kP = 0.0;
  private double kI = 0.0;
  private double kD = 0.0;
  private double kS = 0.0;
  private double kV = 0.0;
  private double kA = 0.0;

  private final StatusSignal<Voltage> masterAppliedVolts;
  private final StatusSignal<Voltage> followerAppliedVolts;

  private final StatusSignal<Current> masterSupplyCurrent;
  private final StatusSignal<Current> followerSupplyCurrent;

  private final StatusSignal<Current> masterTorqueCurrent;
  private final StatusSignal<Current> followerTorqueCurrent;

  private final StatusSignal<Temperature> masterTemperature;
  private final StatusSignal<Temperature> followerTemperature;

  private final StatusSignal<AngularVelocity> masterRPS;
  private final StatusSignal<AngularVelocity> followerRPS;

  public ShooterIOPhoenix6() {
    master = new TalonFX(4);
    follower = new TalonFX(5);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.Feedback.SensorToMechanismRatio = 84 / 40;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 60.0;
    config.CurrentLimits.StatorCurrentLimit = 100;

    controllerConfig.kP = this.kP;
    controllerConfig.kI = this.kI;
    controllerConfig.kD = this.kD;
    controllerConfig.kS = this.kS;
    controllerConfig.kV = this.kV;
    controllerConfig.kA = this.kA;

    master.getConfigurator().apply(config);
    follower.getConfigurator().apply(config);
    master.getConfigurator().apply(controllerConfig);
    follower.getConfigurator().apply(controllerConfig);

    follower.setControl(new Follower(master.getDeviceID(), MotorAlignmentValue.Opposed));

    masterAppliedVolts = master.getMotorVoltage();
    followerAppliedVolts = follower.getMotorVoltage();

    masterSupplyCurrent = master.getSupplyCurrent();
    followerSupplyCurrent = follower.getSupplyCurrent();

    masterTorqueCurrent = master.getTorqueCurrent();
    followerTorqueCurrent = follower.getTorqueCurrent();

    masterTemperature = master.getDeviceTemp();
    followerTemperature = follower.getDeviceTemp();

    masterRPS = master.getVelocity();
    followerRPS = follower.getVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        masterAppliedVolts,
        followerAppliedVolts,
        masterSupplyCurrent,
        followerSupplyCurrent,
        masterTorqueCurrent,
        followerTorqueCurrent,
        masterTemperature,
        followerTemperature,
        masterRPS,
        followerRPS);

    master.optimizeBusUtilization();
  }

  private VoltageOut voltageControl(VoltageOut controller, double voltage) {
    return controller.withOutput(MathUtil.clamp(voltage, -12.0, 12.0));
  }

  @Override
  public void setVoltage(double voltage) {
    master.setControl(voltageControl(voltageRequest, voltage));
  }

  @Override
  public void setRPS(double rotations) {
    master.setControl(velocityRequest.withVelocity(rotations));
  }

  @Override
  public void stop() {
    master.setVoltage(0);
  }

  @Override
  public void setPID(double kP, double kI, double kD) {
    controllerConfig.kP = kP;
    controllerConfig.kI = kI;
    controllerConfig.kD = kD;

    master.getConfigurator().apply(controllerConfig);
    follower.getConfigurator().apply(controllerConfig);
  }

  @Override
  public void setFF(double kS, double kV, double kA) {
    controllerConfig.kS = kS;
    controllerConfig.kV = kV;
    controllerConfig.kA = kA;

    master.getConfigurator().apply(controllerConfig);
    follower.getConfigurator().apply(controllerConfig);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.masterAppliedVolts = masterAppliedVolts.getValueAsDouble();
    inputs.followerAppliedVolts = followerAppliedVolts.getValueAsDouble();

    inputs.masterSupplyCurrent = masterSupplyCurrent.getValueAsDouble();
    inputs.followerSupplyCurrent = followerSupplyCurrent.getValueAsDouble();

    inputs.masterTorqueCurrent = masterTorqueCurrent.getValueAsDouble();
    inputs.followerTorqueCurrent = followerTorqueCurrent.getValueAsDouble();

    inputs.masterTemperature = masterTemperature.getValueAsDouble();
    inputs.followerTemperature = followerTemperature.getValueAsDouble();

    inputs.masterRPS = masterRPS.getValueAsDouble();
    inputs.followerRPS = followerRPS.getValueAsDouble();
  }
}
