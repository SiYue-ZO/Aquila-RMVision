# Hikrobot MVS ARM64 runtime provenance

Imported unchanged from `hikSDK/include/` and `hikSDK/lib/arm64/` in:

- Upstream mirror: https://github.com/chenjunnn/ros2_hik_camera
- Fixed commit: `ebe1f1a934efc0b1fcb75758c0a34fdb56dcd0f3`
- Archive: https://codeload.github.com/chenjunnn/ros2_hik_camera/tar.gz/ebe1f1a934efc0b1fcb75758c0a34fdb56dcd0f3
- Runtime-reported `MV_CC_GetSDKVersion()`: `0x03020003` (3.2.0.3)
- Imported 2026-12-29. Per-library SHA256 values are in `manifest.json`.

Only Hikrobot headers and the five ARM64 runtime libraries were imported; no ROS source or x86 runtime is included. `libMvCameraControl.so` loads transport/processing libraries at runtime, so inspecting its ELF `DT_NEEDED` alone is insufficient.

## Copyright and licensing

These SDK headers and binaries are third-party Hikrobot vendor material, not original project code. The fixed upstream archive contains no LICENSE, COPYING, NOTICE, or SDK redistribution terms. Its publication on GitHub does not establish a redistribution license. No project license is asserted over these files and no blanket MIT/Apache license is inferred from the ROS wrapper. Preserve vendor files unchanged and obtain applicable MVS license/redistribution terms from Hikrobot before distributing a release containing these binaries. The SDK source is not included.

The upstream runtime uses `.` RPATH entries internally. Deployment launches with a narrowly scoped `LD_LIBRARY_PATH` pointing at this runtime directory; do not assume `$ORIGIN` propagation from the main executable resolves its `dlopen` dependencies.
