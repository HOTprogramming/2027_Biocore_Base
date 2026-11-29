package first.robot.vision;

import first.robot.constants.VisionConstants;
import first.robot.drive.Drivetrain;
import java.util.ArrayList;
import java.util.List;

/** The HOTVision cameras. Each loop, adds every trusted camera pose to the drivetrain. */
public final class Vision {
  private final Drivetrain drivetrain;
  private final List<Camera> cameras = new ArrayList<>();

  public Vision(Drivetrain drivetrain) {
    this.drivetrain = drivetrain;
    for (String name : VisionConstants.CAMERAS) {
      cameras.add(new Camera(name));
    }
  }

  /** Robot calls this every loop, after the drivetrain has updated. */
  public void update() {
    for (Camera camera : cameras) {
      camera.update(drivetrain);
    }
  }
}
