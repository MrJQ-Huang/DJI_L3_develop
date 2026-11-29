# AT128P and camera clock synchronization on THOR

This deployment synchronizes sensor clocks, not camera exposure or LiDAR
scan phase. It does not change camera settings, AT128 acquisition parameters,
angle correction, IP routes, or ARS548 configuration.

## Clock hierarchy

```text
NTP -> CLOCK_REALTIME -> camera PHC (mgbe3_0, PTP time)
                         |-> UDPv4/E2E -> six cameras
                         |-> phc2sys, offset 0 -> LiDAR PHC (mgbe2_0)
                                                  |-> L2/gPTP -> AT128P
```

Both network PHCs follow the same time base, although their advertised
master identities differ: camera `742554fffe282121`, AT128
`742554fffe282120` on this THOR. No second process disciplines the system
clock. Camera services are prerequisites; see
[camera setup](../hikrobot_mvs/PTP.md).

## Verified device and switch

- AT128P: `192.168.1.202`, MAC `ec:9f:0d:05:47:3e`.
- Read-only PTC command `0x26` returned `01 03 00 01 00`: enabled,
  profile 3 (AUTOSAR), domain 0, L2, Non-TSN. These settings were not changed.
- PTC lock threshold command `0x3a` returned `00 01` (1 microsecond).
- Packet capture confirmed transportSpecific 1, multicast
  `01:80:c2:00:00:0e`, and Pdelay_Req messages from two different devices
  on the shared switch.

The ordinary switch forwards these messages but is not verified as a PTP
transparent/boundary clock. Unmodified linuxptp reports unexpected peer
identities in this topology. The dedicated build applies the multi-peer
Pdelay request handling from the
[Hesai Non-TSN guidance](https://hesaitechnology.github.io/dev/docs/how_to_guides/ptp_sync_application/).
Only that receive-side change is needed: this master inhibits its own delay
requests. It must NOT be reused as a P2P slave or boundary clock.

This is a vendor-compatible shared-switch arrangement, not a claim of
standards-compliant P2P link topology or measured switch-delay asymmetry.
Other devices on the switch can hear the multicast master and may also
follow it. ARS548 synchronization is not certified by these checks.

## Build and install

Run from the repository root on the THOR host:

```bash
sudo apt-get install linuxptp build-essential curl patch
bash drivers/hesai_at128/scripts/build_ptp_master.sh
sudo bash drivers/hesai_at128/scripts/install_ptp.sh
```

The build pins linuxptp v4.0 and verifies the source archive SHA-256.
Source and binaries stay in the ignored driver `build/ptp-master` directory.
The installed binary is `/usr/local/libexec/agps-ptp4l-at128`; the system
`/usr/sbin/ptp4l` used by the cameras is untouched. Both new services are
enabled for startup. If the Docker-created build directory is root-owned,
create only `build/ptp-master` with ownership for the host build user first.

Allow at least 30 seconds after startup for PHC and sensor convergence,
then check actual sensor diagnostics, not just active service status:

```bash
systemctl status agps-at128-phc agps-at128-ptp
sudo pmc -u -t 1 -s /run/agps-at128-ptp -b 0 \
  'GET DEFAULT_DATA_SET' 'GET TIME_PROPERTIES_DATA_SET' 'GET PORT_STATS_NP'
python3 tools/at128_ptp.py --duration 60 \
  --expected-master 742554fffe282120 --output /tmp/at128_ptp_check.json
```

Use the actual master identity reported by `DEFAULT_DATA_SET` if moving
to another host. The checker performs read-only PTC requests and does not
consume point-cloud packets or take an acquisition handle. It requires
Slave (standard PTP port state 9), the expected master identity, and
advancing diagnostic ingress timestamps. Offset statistics are the
sensor's reported servo residuals, not independent ground-truth accuracy.
The camera SDK has a different enum, where Slave is 8.

To stop only the new services:

```bash
sudo systemctl disable --now agps-at128-ptp agps-at128-phc
```

Do not record across service restarts or clock steps. Recheck after a
sensor power cycle; power-cycle persistence/recovery is not yet tested.

## Data timestamps

Observed point-cloud per-point `timestamp` values follow the PTP time
domain, as do the camera raw timestamps. Camera ticks are 1 GHz with PTP
enabled; the SDK point timestamps are seconds. With the current master
properties, convert either to Unix UTC by subtracting 37 seconds. Read
`currentUtcOffset` instead of permanently hard-coding this value in fusion
code. Do not subtract twice. UTC traceability is not certified.

The existing ROS `PointCloud2.header.stamp` is still host publish/arrival
time (`bridge.cc`), not device sampling time. This deployment does not
silently change that interface contract. Use the per-point timestamp for
device-time comparison; host arrival differences include scan assembly,
transport and scheduling and are not PTP servo errors.

## Local validation artifacts

The `data/timing` directory contains the diagnostic JSON records and a
point-cloud timestamp smoke test, not portable calibration constants.
The startup diagnostic run deliberately detected stale readings during
the master's initial election; use the settled run for offset statistics.
Clock alignment alone does not ensure simultaneous observations.

Verified on 2026-09-29:

- `at128_ptp_settled_20260929.json`: 60 one-second samples, all Slave,
  all expected master, all diagnostic ingress times advancing. Reported
  offset mean 34.35 ns, range -332 to +606 ns, population standard
  deviation 168.70 ns, maximum absolute value 606 ns.
- `camera_ptp_with_at128_20260929.json`: all six cameras remained Slave
  for 60 samples each while the new master was running.
- `at128_ptp_point_times_20260929.json`: 244 point-cloud frames in a
  25-second test including driver startup. First-point raw PTP timestamps
  were approximately 37 seconds ahead of host UTC; after UTC conversion,
  host receipt minus first-point time ranged from 64.54 to 262.54 ms
  (mean 69.90 ms). This includes scan assembly and startup, NOT clock offset.
- Master packet counters confirmed matching Pdelay request/response and
  follow-up counts (120 each at the verification snapshot).
- Four focused diagnostic unit tests, shell syntax checks and systemd unit
  validation passed. Sensor reboot and long-duration stress tests remain.
