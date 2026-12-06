# Program and R1 Data Release

This branch contains the team program plus the completed R1 localisation comparison. It includes 15 measured runs, their original records/configuration snapshots, derived reports, final map and graph assets, and the core evaluation ROS packages.

Read `evaluation_support/LOCALISATION_EXPERIMENT_README.md` for R1 and `evaluation_support/RESCUE_EXPERIMENT_README.md` for the separate rescue application. The team root README retains its GitHub integration instructions. `evaluation_support/DEPLOYMENT.md` describes a new-host manual reproduction.

The release omits interactive remote execution tools, automatic experiment schedulers, automatic map-driving programs and other unpublished-route data. Its history is based directly on the GitHub main branch, so excluded scripts from local development branches are not introduced as hidden ancestor commits.

`experiments/R1/release_manifest.json` records the source snapshot, raw-data hashes, included assets and exclusion policy. Historical trial manifests remain unchanged. They may name omitted development tools by hash; this preserves measurement provenance without distributing those tools.

The new source layout has a declarative Nav2 launch file and the standard ROS fixed-waypoint action client. These are experiment components, not chat-controlled remote automation. The fixed-waypoint client remains necessary to inspect goal sequencing, timeout rules and recorded outcomes.
