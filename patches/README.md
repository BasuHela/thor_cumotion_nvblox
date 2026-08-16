# patches/

Local changes to pinned upstream submodules, kept as diffs so the submodules
themselves can track clean **public** upstream commits.

## isaac_ros_cumotion-fr3-endpoint-fixes.patch

FR3 planning-endpoint fixes, diffed against NVIDIA `isaac_ros_cumotion`
`release-4.5` (base commit `9a26303`). Applied automatically by `../setup.sh`.

Manual apply / revert:

```bash
cd ../src/isaac_ros_cumotion
git apply ../../patches/isaac_ros_cumotion-fr3-endpoint-fixes.patch          # apply
git apply -R ../../patches/isaac_ros_cumotion-fr3-endpoint-fixes.patch       # revert
```

What it changes (see `docs/architecture.md` for the full rationale):

- `ExtractTrajectoryPoints`: ceil-based sample count + explicit domain endpoint
  so the final trajectory interval is not dropped.
- `EnforceExactCSpaceEndpoint` (new): snap the final c-space waypoint to the
  exact joint goal, zeroed terminal velocity/acceleration, with a 0.05 rad
  reject threshold.
- Regression + unit tests.
