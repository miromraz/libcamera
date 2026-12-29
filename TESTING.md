# Offline checks · 29 December 2026

Both overlays were prepared against the SHA-256 checked libcamera 0.7.2 archive. The ARM64 builds used GCC, Meson, Ninja, CAMSS and simple pipelines and IPAs, GStreamer and GPU software ISP support. No camera, microphone, private tuning or phone media was used.

## Pipeline

All four A52 and eight of ten Pixel executables under `test/camss` passed in QEMU user mode. Pixel `camss-bps` skipped without external BPS reference vectors. Pixel `camss-gyro` failed the missing-executable assertion under emulation. The same test source passed natively on Linux. That discrepancy remains open.

## Image processing algorithms

All 19 CAMSS executables under `test/ipa` compiled for ARM64. The first emulated pass used a 40 second timeout per executable. Ten passed, five skipped and four exceeded the timeout. The skips were Pixel `camss-google-af` and A52 `camss-ipe-video`, `camss-photo`, `camss-hdr` and `camss-ipe-preview`. The private input fixtures are excluded. The initial timeouts were Pixel `camss-motion`, `camss-expo`, `camss-stock-af` and `camss-zoom-ae`.

All four slow tests passed on a second run with a 240 second limit per executable. The final IPA result was 14 passes and 5 skips.

The checks covered individual executables. Other Meson test invocations, the upstream suite and live image quality remain unverified.
