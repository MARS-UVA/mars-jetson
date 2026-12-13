# MARS Jetson contributor guide

## Plan and work in small steps

1. Before writing code, agree on a plan with the developer. Explain what will
   change, why each decision makes sense, and how the developer can verify it.
   Wait for the developer to approve the plan. Discuss and get approval for
   changes to the plan before implementing them.
2. Prefer the simplest implementation that meets the agreed requirements.
   Reuse existing code where it fits. If added complexity seems necessary,
   explain why the simpler approach falls short and ask the developer before
   implementing it.
3. Implement one focused, independently reviewable change at a time. Keep
   each step small enough for the developer to follow in the Git history.
   Decline requests to bundle multiple steps into one large change. Resume
   with the next agreed step after the user commits the current one.
4. After each step, explain how to verify it and wait for the user to confirm
   it works before starting the next step. If verification fails, resolve the
   current step with the user. If the user says they cannot run the check,
   run what checks you can, report what remains unverified, and proceed with
   the agreed plan once the user commits the step.

## Git ownership

The user handles all Git operations, including creating or switching branches,
staging, committing, merging, and pushing. Preserve existing work. The team
works on feature branches and merges `develop` into the feature branch before
retesting for PR review.

## Before editing

- Find the affected ROS 2 package under [`src/`](src/) and read its README,
  `package.xml`, tests, and relevant launch or configuration files. Trace the
  behavior from its normal entry point before changing it. For integrated
  behavior, start at [`startup/launch/launch.py`](src/startup/launch/launch.py).
- Check callers and consumers before changing a ROS interface or launch
  default. For topics and transforms, verify the message type, QoS, frame,
  clock, and publisher ownership where relevant. Shared ROS interfaces live
  in the [`mars-ros-interfaces` submodule](src/mars-ros-interfaces/README.md).
- Confirm which backend the task affects: `gazebo`, `mock`, or `serial`.
  Validate autonomy in Gazebo before physical trials. Coordinate live hardware
  tests with the team before running commands that can move the robot.

## Build and test

- Use the [ROS 2 Jazzy dev container](.devcontainer/README.md). Build from the
  workspace root with `colcon build --symlink-install` and
  `source setup_terminal.sh` before running ROS CLI checks in a new terminal.
- Run the affected package tests with
  `colcon test --packages-select <package>` and inspect
  `colcon test-result --verbose`. When a change affects the integrated graph,
  exercise the relevant launch path. For Gazebo, start with
  `./deploy.sh robot_backend:=gazebo`.
- Give the user a summary for the PR with the behavior change, the commands
  you ran and their results, and any simulation or hardware checks still
  pending.

## Document package changes

Keep the package README current when you add a package or change its behavior,
interface, dependencies, or test procedure. Start with what a teammate needs to
run and verify the package.

- **Purpose.** Explain what the package does and when to use it.
- **ROS interfaces.** List relevant published and subscribed topics, services,
  and actions. Include names, types, and behavior a caller needs to know.
- **Implementation and dependencies.** Explain the main method and why the
  important dependencies are needed.
- **Testing.** Give copy-pasteable commands, their prerequisites, and the
  expected result. State whether the procedure uses simulation or hardware.

Plan the outline around the reader's task, check it against the implementation,
and edit for clarity. Link to existing setup instructions or longer design notes
where they apply.
