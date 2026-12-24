from pathlib import Path
import re

project_dir = Path(__file__).resolve().parent

source = project_dir / (
    "turtlebot3_ws/install/turtlebot3_gazebo/share/"
    "turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf"
)

output = project_dir / "warehouse_robot_models"
output.mkdir(exist_ok=True)

if not source.exists():
    raise SystemExit(f"Model not found: {source}")

original = source.read_text()

for i in range(1, 9):
    name = f"waffle_{i}"
    sdf = original

    # Give this robot its own differential-drive topics.
    sdf, count = re.subn(
        r'(<plugin[^>]*name="gz::sim::systems::DiffDrive"[^>]*>'
        r'.*?<topic>)cmd_vel(</topic>.*?</plugin>)',
        rf'\g<1>/model/{name}/cmd_vel\g<2>',
        sdf,
        count=1,
        flags=re.S
    )
    if count != 1:
        raise SystemExit(f"Could not configure DiffDrive for {name}")

    sdf, count = re.subn(
        r'(<plugin[^>]*name="gz::sim::systems::DiffDrive"[^>]*>'
        r'.*?<odom_topic>)odom(</odom_topic>.*?</plugin>)',
        rf'\g<1>/model/{name}/odom\g<2>',
        sdf,
        count=1,
        flags=re.S
    )
    if count != 1:
        raise SystemExit(f"Could not configure odometry for {name}")

    # Give this robot its own joint-state topic.
    sdf, count = re.subn(
        r'(<plugin[^>]*name="gz::sim::systems::JointStatePublisher"[^>]*>'
        r'.*?<topic>)joint_states(</topic>)',
        rf'\g<1>/model/{name}/joint_states\g<2>',
        sdf,
        count=1,
        flags=re.S
    )
    if count != 1:
        raise SystemExit(f"Could not configure joint states for {name}")

    destination = output / f"{name}.sdf"
    destination.write_text(sdf)
    print(f"Generated: {destination}")

print("\nAll eight robot configurations generated successfully.")
