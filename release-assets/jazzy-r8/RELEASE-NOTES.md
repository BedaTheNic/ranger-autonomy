# Jazzy R8 · supervised Ranger testing

Linux/amd64 candidate for an existing Hero installation with external localization. Includes continuous holonomic steering corrections, bend and passage tracking, guarded restart after temporary obstruction, finite-ray-only scan clearing, and a checked slow approach to the final goal.

The updater stages a separate installation. It preserves the site's CAN settings and footprint escape preference. The operator starts services, records, checks readiness and explicitly arms the existing gateway. The test scripts never send a goal. The stock 738 × 500 mm footprint has zero padding. Measure the loaded robot and verify the actual base model and steering feedback before motion.

One transferred west route remained unreliable in simulation and one long run needed two local retries. The physical robot has not been validated on this revision. Start with a supervised clear-space test. See ROBOT-TEST.md for recording, stop and rollback instructions.
