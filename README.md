# libcamera for Qualcomm CAMSS on two phones

This repository holds the **changed source files** for two variants of libcamera 0.7.2. Each directory mirrors the upstream source layout. [prepare.py](prepare.py) adds one overlay to a fresh source tree. Choose one device per build. Both overlays modify files with the same names.

## Source and build status · 29 December 2026

| Device | Code to start with | Public build limits |
| --- | --- | --- |
| Google Pixel 4a LTE (sunfish) | [Pipeline handler](sunfish/src/libcamera/pipeline/camss/camss.cpp) and [image processing algorithms](sunfish/src/ipa/camss) from the v32 work | The native algorithms expect external sensor tuning and calibration. Default gamma is linear. |
| Samsung Galaxy A52 4G (SM-A525F, a52q) | [Pipeline handler](a52q/src/libcamera/pipeline/camss/camss.cpp), [IPA](a52q/src/ipa/camss) and [service client](a52q/src/ipa/camss/stock3a_client.cpp) from the a52q13 work, including the frame length margin fix | Lens writes are disabled. The test range is synthetic. Gamma is linear and global tone mapping uses unity gain. The noise filter rejects modes requiring missing gain or kernel tables. |

The core library, CAMSS IPA module and GStreamer plugin cross-compiled for ARM64 for both devices. These public variants have no hardware validation. Firmware, proprietary libraries, tuning, calibration, recorded frames and the respective kernel builds are outside this repository. A successful build alone cannot enable a phone camera.

## Prepare a source tree

Use Python 3.12 or newer from this checkout.

```sh
python3 prepare.py sunfish ../lc-sunfish
python3 prepare.py a52q ../lc-a52q
```

Each command creates a new directory. It checks the SHA-256 of the unmodified libcamera 0.7.2 source archive before extracting it. The download uses a content-addressed Debian snapshot. To work offline, append `--archive /path/to/libcamera_0.7.2.orig.tar.gz` to either command. The source archive is the only download.

## Build one variant

Use a Linux build environment with Meson, Ninja, a C++ compiler, the libcamera build dependencies, GStreamer development headers, EGL and GLES. The example uses a native toolchain. For a cross build pass your Meson cross file at setup. Use a separate build directory for the other device.

```sh
meson setup ../build-sunfish ../lc-sunfish \
  -Dpipelines=camss,simple -Dipas=camss,simple -Dsoftisp-gpu=enabled \
  -Dgstreamer=enabled -Dtest=true -Dcam=disabled -Dqcam=disabled \
  -Ddocumentation=disabled -Dpycamera=disabled -Dlc-compliance=disabled
ninja -C ../build-sunfish -j2 src/libcamera/libcamera.so.0.7.2 \
  src/ipa/camss/ipa_camss.so src/gstreamer/libgstlibcamera.so
meson test -C ../build-sunfish --print-errorlogs camss-exposure-conversion camss-fixed-controls
```

The [Pixel](sunfish/test/camss) and [A52](a52q/test/camss) pipeline tests cover control timing and hardware-facing data structures. In ARM64 user-mode emulation, 12 of 14 pipeline executables passed. Pixel BPS skipped for lack of private vectors. The Pixel gyro test failed at its missing-program check under emulation and passed natively on Linux. See [test notes](TESTING.md) for IPA results and limits.

## Trace a frame

On Pixel, start in `PipelineHandlerCamss::match` for device discovery, `configure` for stream setup, `queueRequestDevice` for buffers and `CamssCameraData::processStats` for feedback. The IPA works out settings for later frames. Pixel uses native C++ implementations of camera algorithms. A52 can ask [external camera services](https://github.com/miromraz/bengalos-camera/tree/main/a52q) for decisions. See [the app repository](https://github.com/miromraz/bengalos-camera) for the kernel links and the optional coordinated Pixel [experiments](experiments).

[Upstream libcamera](https://libcamera.org/) authorship and per-file SPDX notices are retained. See [COPYING.rst](COPYING.rst) and [LICENSES](LICENSES). The phone changes and public export were developed with AI assistance. This is a downstream source snapshot.
