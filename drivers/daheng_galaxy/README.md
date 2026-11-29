# Daheng Galaxy SDK on THOR

The connected polarization camera is MER2-503-23GM-P POL, serial
`FBW26070038`, fixed IP `192.168.1.215/24`. The host is `192.168.1.88`
on `mgbe3_0`. This camera is not one of the six Hikrobot serial bindings.

## Installed runtime (2026-10-16)

Official source:
https://en.daheng-imaging.com/index.php?a=lists&c=index&catid=59&m=content&sylx=23&syxj=44

Official ARM package URL used:
https://en.daheng-imaging.com/uploadfile/2026/0918/20260918014135594.zip

Archive retained at
`/home/agpc/Downloads/Galaxy_Linux_ARM_V2.4.2507_official.zip`.
SHA256: `0294a883ed4a7c5925c4a963e52c529026100fc0562468b2747d6a025783dad8`.
Archive contents identify SDK `2.4.2507.8231`, Python distribution folder
`2.4.2503.9202`; the supplied Python setup metadata reports gxipy
`2.0.2412.9191`. These are the vendor's different component version labels.

Native ARM64 runtime and official Python bindings were installed on the
Ubuntu 24.04 host and in the existing Ubuntu 22.04 `agps` container:

- SDK files: `/opt/Galaxy` (viewer binaries remain in `bin_armv8`).
- Native runtime: `/usr/lib/libgxiapi.so`, `liblog4cplus_gx.so`,
  `GxGVTL.cti`, `GxU3VTL.cti`; followed by `ldconfig`.
- Logging config: `/etc/Galaxy/cfg/log4cplus.properties`.
- Logs: `/var/log/Galaxy` (host directory owned by `agpc`).
- Host Python 3.12: official gxipy package copied to
  `/usr/local/lib/python3.12/dist-packages/gxipy`.
- Container Python 3.10: installed from `/opt/Galaxy/python` using
  `python3 -m pip install --no-deps --no-build-isolation /opt/Galaxy/python`.

The vendor runfile was unpacked and its runtime installed selectively.
Its full installer also edits boot/USB settings, invokes automatic IP
configuration and restarts udev; those steps were not needed for this
GigE camera. No boot configuration or existing MVS installation was changed.
Official GUI tools were retained but have not been launch-tested.

Both environments successfully import gxipy and enumerate the camera.
This establishes runtime compatibility on the tested environments, beyond
the vendor's listed Ubuntu 14.04-20.04 recommendations; it is not a vendor
certification or a long-duration reliability result.

The current container installation is in its writable layer. Recreating
the container requires copying/installing the runtime again, or adding an
explicit image installation step. The host installation persists.
No proprietary SDK binaries are committed to Git.

## Comparison

Run with exclusive access to the polarization camera:

```bash
docker exec -w /workspace -e PYTHONPATH=/workspace agps \
  python3 tools/polar_sdk_compare.py \
  --output data/camera/NEW_polar_sdk_comparison --frames 300
```

The tool requires a new output directory. It checks the exact serial/model,
backs up camera parameters before writes, restores modified parameters and
checks readback after every stage. It does not save camera user sets.
Static SlantLine pattern captures compare byte hashes in both Mono8 and
unpacked Mono12. Real-scene captures then use Mono8, exposure 5 ms,
gain 9 dB, free-running acquisition limited to 10 Hz and 1464-byte packets.
The latter fits the current 1466-byte host MTU. Galaxy may adjust packet
size during stream startup, so it is included in restoration checks.

Raw PNG samples, per-frame IDs/timestamps, effective streaming parameters,
errors and restoration results are retained. Live scenes are sequential;
pixel hashes should only be compared for the static test pattern.
Galaxy's high-level frame API does not supply the same per-image lost
packet counter as MVS; its report retains null for that metric rather
than assuming zero. Frame ID gaps and incomplete frames are checked.

This unit reports `TimestampTickFrequency=125000000`: timestamp ticks
are 8 ns, not 1 ns as on the previously tested CS023 units. The test converts
intervals using that frequency. No timestamp reset or PTP change is made.
A monotonically increasing timestamp alone does not establish UTC alignment
or identify the physical exposure midpoint.

The GUI continues to use its existing MVS backend. Installing Galaxy and
running this comparison does not yet route GUI acquisition through Galaxy
or implement polarization reconstruction.

## Verified comparison result (2026-10-16)

Reports: `data/camera/polar_sdk_comparison_20261016_verified/summary.json`
and the per-stage `mvs.json` / `galaxy.json` files.

| Check | MVS | Galaxy |
| --- | --- | --- |
| Mono8 static pattern | 10 complete frames | 10 complete frames, byte-identical to MVS |
| Mono12 static pattern | 10 complete frames | 10 complete frames, byte-identical to MVS |
| Mono8 real scene | 300 complete frames | 300 complete frames |
| Device timestamp rate | 9.985764 Hz | 9.985764 Hz |
| Host reception rate | 9.985541 Hz | 9.985947 Hz |
| Frame ID gaps | 0 | 0 |
| Increasing device timestamps | Yes | Yes |
| Parameter restore errors | 0 | 0 |

The approximately 30-second live captures used identical streaming node
settings. Reported device intervals were 100.14256 ms. MVS reported zero
lost packets; Galaxy high-level API has no equivalent per-frame metric.
An independent final MVS readback matched the initial pre-test parameters,
including exposure 40 ms, gain 9 dB, Mono8, TestPattern Off,
frame-rate limiter Off and packet size 1500. A separate host Python 3.12
Galaxy test acquired three complete 2448x2048 images and restored packet
size, establishing actual acquisition outside the container as well.

An initial diagnostic run under `data/camera/polar_sdk_comparison_20261016/`
detected Galaxy changing packet size from 1500 to 1464 during stream start.
That change was restored, packet size was added to the test's restoration
journal, and the complete verified run above was performed. The earlier
diagnostic reports are retained rather than overwritten.

Conclusion: both SDKs support the tested raw acquisition path; the test
does not demonstrate superior Galaxy throughput or long-duration stability.
Galaxy can now be used for a future official camera backend. PTP,
cross-camera triggering and polarization reconstruction remain untested
in this comparison.
