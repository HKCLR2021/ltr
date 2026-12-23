# ltr

ROS 2 (Humble) C++ library that wraps the LTR topics behind a small,
stable API so other packages can command the robot dog.

---

## Prerequisites

- **ROS 2 Humble** (tested on Humble; other distros likely work but are not
  supported).
- **`rmw_cyclonedds_cpp` must be the active RMW implementation.**

  ```bash
  sudo apt install ros-humble-rmw-cyclonedds-cpp

---
