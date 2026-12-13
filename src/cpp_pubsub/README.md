# cpp_pubsub

A minimal ROS 2 C++ (`rclcpp`) publisher/subscriber example package. It demonstrates basic topic-based communication using `std_msgs/msg/String` over the `chatter` topic.

## Overview

`cpp_pubsub` provides two ROS 2 nodes:

- **`talker`** (`minimal_publisher`): Publishes incrementing `"Hello ROS 2! Count: <n>"` messages to the `chatter` topic at 2 Hz.
- **`listener`** (`minimal_subscriber`): Subscribes to the `chatter` topic and logs every received message to the console.

## Package Structure

```text
cpp_pubsub/
├── CMakeLists.txt        # Build configuration for talker and listener executables
├── package.xml           # ROS 2 package manifest and dependencies
├── include/
│   └── cpp_pubsub/       # Header directory (currently unused)
└── src/
    ├── publisher.cpp     # MinimalPublisher node (talker executable)
    └── subscriber.cpp    # MinimalSubscriber node (listener executable)
```

## Architecture & How It Works

```text
+-------------------+      std_msgs/msg/String       +--------------------+
| minimal_publisher | -----------------------------> | minimal_subscriber |
|   (talker node)   |         topic: chatter         |  (listener node)   |
+-------------------+      2 Hz (500 ms timer)       +--------------------+
```

### `talker` (`src/publisher.cpp`)
- **Node name:** `minimal_publisher`
- **Publisher:** `chatter` (`std_msgs::msg::String`, QoS queue depth `10`)
- **Timer:** `500ms` wall timer (2 Hz)
- **Behavior:** Increments an internal counter `count_`, formats `"Hello ROS 2! Count: <count_>"`, logs it via `RCLCPP_INFO`, and publishes it on `chatter`.

### `listener` (`src/subscriber.cpp`)
- **Node name:** `minimal_subscriber`
- **Subscription:** `chatter` (`std_msgs::msg::String`, QoS queue depth `10`)
- **Behavior:** Invokes a lambda callback whenever a message arrives on `chatter` and logs `"I heard: '<data>'"` via `RCLCPP_INFO`.

## Dependencies

- ROS 2 (`rclcpp`)
- `std_msgs`
- `ament_cmake` (build tool)
- `ament_lint_auto`, `ament_lint_common` (testing/linting)

## Setup & Build

From the root of your ROS 2 workspace (e.g., `~/ros2_ws`):

1. **Source your ROS 2 installation** (replace `<distro>` with your installed ROS 2 distribution, such as `humble` or `jazzy`):
   ```bash
   source /opt/ros/<distro>/setup.bash
   ```

2. **Build the package with `colcon`:**
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select cpp_pubsub
   ```

3. **Source the workspace overlay:**
   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

## Running the Nodes

Open two terminals (with both ROS 2 and `~/ros2_ws/install/setup.bash` sourced in each):

**Terminal 1 — Start the publisher:**
```bash
ros2 run cpp_pubsub talker
```

**Terminal 2 — Start the subscriber:**
```bash
ros2 run cpp_pubsub listener
```

### Useful Inspection Commands

```bash
# List active nodes
ros2 node list

# List active topics
ros2 topic list

# Echo messages directly from the CLI
ros2 topic echo /chatter
```
