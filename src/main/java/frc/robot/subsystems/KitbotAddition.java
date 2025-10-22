// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class KitbotAddition extends SubsystemBase {
  
  private final TalonSRX KitMotor;
  
  /** Creates a new KitbotAddition. */
  public KitbotAddition() {
    KitMotor = new TalonSRX(33);
  }

  public Command FishFryBurger(double speed) {
    return Commands.run(() -> {KitMotor.set(ControlMode.PercentOutput, speed);}
    , this);
  }

  // public alternateshootcommand() {
  //   KitMotor.set(ControlMode.PercentOutput, 1);
  // }

  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
