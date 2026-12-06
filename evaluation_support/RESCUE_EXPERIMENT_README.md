# Unknown-Environment Rescue Experiment

This application experiment is separate from the known-map R1 localisation comparison. It combines online SLAM, frontier exploration, RGB-D person perception, target handoff, verified stopping and mission monitoring.

The team's authoritative integration and terminal-by-terminal startup instructions remain in the repository root `README.md`. Module-specific instructions remain in their GitHub-synchronised READMEs. Their exact upstream versions are recorded in `evaluation_support/upstream_readme_sources.json`.

## Recorded workflow

Start the simulator and sensor interfaces, online SLAM, perception and the automatic target handoff before starting the rescue mission. Confirm map, odometry, clock and the complete sensor-to-map TF chain. The mission explores until it accepts a valid target. In hold mode it cancels navigation, checks stopping, publishes the target/alert and enters `TARGET_HOLD` for an operator decision.

Search time is measured from entering exploration to acceptance of the first valid rescue target. It is not fixed-waypoint route completion time. Initialisation and undocking are separate stages. Simulation and wall-clock durations are distinct measurements, especially when the simulator runs below real time.

## Data and interpretation

Keep the original per-run mission logs and alerts. Relevant records include `SEARCH_RESULT`, the reported map-frame target coordinates, `TARGET_STOPPING`, `TARGET_HOLD` and any operator-requested return outcome. A status log alone does not prove target-coordinate accuracy, complete mapping or the absence of every physical collision.

Three target-position groups describe different rescue scenarios, not three localisation algorithms. Preserve failed or interrupted runs and distinguish them from completed missions. Synthetic demonstrations are not measured repetitions and must not enter reported success rates or timing statistics.

Reset the simulator and stateful SLAM, perception, handoff and mission nodes consistently between independent repetitions. Driving the robot back to spawn does not reset cached targets or mission timers. Saving a log with `tee` overwrites an existing filename unless append mode is explicitly used, so use a separate directory for every run.

## Current scope

The rescue application experiments are complete and are not being repeated by the localisation study. Do not start the rescue mission, frontier exploration or vision stack alongside a measured R1 trial. The known-map comparison has a separate fixed-waypoint protocol described in `LOCALISATION_EXPERIMENT_README.md`.

The web console is a monitoring client; starting or stopping it does not itself establish that the robot has stopped. Its upstream usage guide is `group7_web_console/README.md`.
