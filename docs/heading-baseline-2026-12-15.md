# Android RGB3D heading baseline · 2026-12-15

This branch freezes the Heading-L source corresponding to the Android test build that was installed and judged satisfactory in an initial on-device check. It is a baseline, not a claim of calibrated distance accuracy or final point-cloud acceptance.

## Changes
- Keep recent visual observations in the sliding window and move IMU biases with the rest of their frame state.
- Repropagate IMU preintegration before a solve, using the same linearization during the solve and marginalization.
- Transform the marginalization prior with the world frame. Preserve initialization and compute heading recovery from relative rotation during tracking.
- Retain colored 3D interaction, PLY export and the existing recorder. No camera recalibration or synthetic map geometry was added.

## Build the test configuration
Set the Android SDK path through local configuration. Use the repository Gradle wrapper and the SDK/NDK versions specified by the project.

```sh
cd MyApplication
bash gradlew :app:assembleDebug :app:testDebugUnitTest \
  -PscanPairs=true -PscanSources=true -PrecStationary=true
```

The installed build was arm64-v8a and passed 8 Android JVM tests. Its APK SHA-256 was `7c25e7373b17d52eea0aad5a80f550386f69e2a5c009be41f7dd2ee915b34d5d`. A rebuild can differ by toolchain, timestamps or signing key; the hash identifies the tested artifact, not every rebuild.

## Scope of validation
The host replay used the same recording with three sampling starts. Without concurrent build load, all three finished without resetting: peak finite-position departures were 2.27, 4.06 and 3.16 cm. With partial build overlap they were 1.22, 4.06 and 3.16 cm. The motion check preserved 520 reliable positions out of 614 and five independently checkable movement legs. These are replay results, not measurements of Android real-time performance or absolute distance accuracy.

No recordings, device data, signing keys, APK binaries or local SDK configuration are committed.
