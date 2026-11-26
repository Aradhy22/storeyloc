# Local patches on pinned upstreams

Patches are plain `git diff` output against the SHA pinned in `storeyloc.repos`.

| Patch | Upstream | What it does |
|---|---|---|
| `strataslam/0001-stairs-height-barometer-and-stairwell-tracking.patch` | StrataSLAM | Phase 3: stairs height from barometer, stairwell tracking. Applied by hand (see docs/results/phase3.md). |
| `lidar_localization_ros2/0001-gicp-hessian-degeneracy-and-solution-remapping.patch` | lidar_localization_ros2 | Phase 4 T6a: per-scan GICP Hessian degeneracy detection (published in `/alignment_status`) and optional solution remapping (Zhang, Kaess, Singh, ICRA 2016). Everything is off by default; with the defaults the behaviour is unchanged. Applied by `scripts/import_sources.sh` (idempotent). |

New parameters of the localizer patch (all default off or inert):
`enable_gicp_degeneracy_diagnostics` (false), `degeneracy_remap_enabled` (false),
`degeneracy_translation_eigenvalue_threshold` (2.0, per-inlier normalised, 1/m^2),
`degeneracy_rotation_eigenvalue_threshold` (0.0 = rotation never flagged), `degeneracy_covariance_std_m` (5.0).
The H convention and the normalisation are documented in the header `include/lidar_localization/gicp_degeneracy_policy.hpp` of the patch; dev-run evidence in `data/results/phase4/t6a/`.
