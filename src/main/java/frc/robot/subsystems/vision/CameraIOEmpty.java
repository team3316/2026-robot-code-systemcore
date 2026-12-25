package frc.robot.subsystems.vision;

public class CameraIOEmpty implements CameraIO {
  private final String name;

  public CameraIOEmpty(String name) {
    this.name = name;
  }

  @Override
  public String getName() {
    return name;
  }

  @Override
  public void updateInputs(CameraIOInputs inputs) {}
}