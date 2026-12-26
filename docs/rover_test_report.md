# 4WD Rover: Combined Test Report (link stability, encoders, floor runs)

Date: 2026-12-24; updated 2026-12-26 (see section 10 for the stop fix `bbbf350`, firmware `469bb57`, single-hop Termux link and the camera work). Sections 1-9 describe the 2026-12-24 state (`trim_l` 1.35, no stop fix, two Wi-Fi hops) unless marked updated. Rig: STM32 NUCLEO-F446RE + ESP32 UART-UDP bridge (`10.154.100.180`) + ROS 2 Jazzy `uros_agent` (Docker, UDP 8888) + web console `http://10.154.100.84:8090`. Power: one 2S pack per motor side. Two Wi-Fi hops (PC test mode).

## 1. Summary

| Area | Result | Status |
|---|---|---|
| micro-ROS session drops (every ~15-20 s) | Mostly fixed: from one drop per 15-20 s to 1 drop in 3 min (then 0 in 3 min with the console clock fix). Remaining drops are multi-second Wi-Fi outages. | Mostly fixed |
| Console "Disconnected" flashes / yaw jumps | Caused by the Docker/WSL clock stepping back ~23 s. Fixed by using `time.monotonic()`. | Fixed |
| Encoders | Unusable while motors run: 4,000-10,000 raw edges/s per channel vs ~100-200 real. Cause (motor EMI vs slot chatter) not yet separated. | Open |
| Encoder labels vs wheels | Front-right wheel is read as channel `FL`. Other three wheels not mapped. | Open |
| Left/right motor wiring | Correct (left back / right forward for a CCW command). | Verified |
| Straight driving | 2026-12-24 (`trim_l` 1.35): drifts and varies run to run (-16 deg to +21 deg per 2 s). Operator saw it veer right with the original packs, and still drift slightly after the swap. Pack swap result inconclusive. **Updated:** on `469bb57` (`trim_l` 1.50, boosted gyro PID) the operator reports a straight run of -0.1 deg yaw (single run, not re-measured here). | Improved, needs repeat runs |
| 90/180 deg turns | 2026-12-24: symmetric left/right; error is stopping (coast 12-29 deg), operator saw a noticeable overshoot. **Updated:** fast kick-free stop in `bbbf350`; with a clean link, 75 deg cuts landed at -86.5, -88.5, -91.2 (right) and +93.1 (left) deg, coast 9-17 deg. Runs with IMU gaps over ~200 ms were worse (see section 10). | Improved (clean link) |

## 2. Link stability and session drops

### Root causes found
1. **Proton VPN** (full-tunnel routes, metric 1) blocked LAN traffic: pings to the ESP32 and gateway failed with "General failure". Disconnecting it fixed reachability.
2. **ESP32 Wi-Fi quality:** with VPN off, pings to the ESP32 still showed 30-43% loss, median 165-270 ms, max 1.2 s, while the gateway showed 0% loss. ESP32 RSSI is -15 to -22 dBm, i.e. very strong (likely sitting right next to the AP), so receiver overload is suspected.
3. **Ping strictness:** `rmw_uros_ping_agent(100, 2)` plus a 5-error publish limit made brief outages fatal. STM32 log showed "Agent ping lost (3 misses)" = a real multi-second outage, not just a strict timeout.
4. **Docker/WSL clock steps back ~23 s** intermittently (measured: container clock -23 s and -24 s in 2 of 12 samples). The console used `time.time()`, causing false "Disconnected" and yaw jumps (for example -65 deg).
5. Bridge and UART are healthy: 0 CRC errors, 0 overflows, worst loop gap ~28-30 ms (OLED). ESP32 sends only ~12 UDP packets/s (micro-ROS batches), so a "150 packets/s" theory was wrong.

### Changes made
| File | Change |
|---|---|
| `stm32_rover_fw/Core/Src/uros_app.c` | Ping 400 ms x3 attempts, disconnect after 3 consecutive misses; `UROS_MAX_PUB_ERRORS` 5 -> 25; telemetry publishers best-effort; `cmd_vel` best-effort (`estop` stays reliable); ticks/PWM feedback ~17 Hz |
| `uart_udp_bridge/uart_udp_bridge.ino` | `WIFI_POWER_19_5dBm`; `[STATS]` serial line every 2 s |
| `manual_rover_web.py` (outside repo) | sensor-data QoS; "connected" = any topic within 3 s; monotonic clock |

The ~3-4 s motor cutoff fail-safe (500 ms watchdog, PB5 LOW on disconnect) was deliberately kept.

### Drop counts
| Condition | Result |
|---|---|
| Original | session drop every ~15-20 s |
| Ping fix only | still dropping (sessions destroyed several times per 30 s) |
| VPN off + 19.5 dBm | 1 drop in 3 min |
| + console monotonic clock | 225/225 samples connected, 0 `destroy_session` in 3 min |

## 3. Wheels-lifted sweeps (existing tick topic)

Edge rate per channel (edges/s) at different PWM. Counts are signed by commanded direction, and rates are inflated by noise (section 4).

First 12-level sweep (v = 0.01 ... 0.55 m/s):

| v | pwmL | pwmR | FL | RL | FR | RR | RL/FL | FR/RR |
|---|---|---|---|---|---|---|---|---|
| 0.01 | 491 | 488 | 388 | 455 | 195 | 441 | 1.17 | 0.44 |
| 0.03 | 517 | 502 | 422 | 456 | 228 | 452 | 1.08 | 0.50 |
| 0.05 | 535 | 523 | 280 | 325 | 182 | 323 | 1.16 | 0.56 |
| 0.08 | 572 | 548 | 387 | 411 | 197 | 400 | 1.06 | 0.49 |
| 0.11 | 606 | 574 | 412 | 444 | 210 | 434 | 1.08 | 0.48 |
| 0.15 | 654 | 606 | 374 | 401 | 184 | 395 | 1.07 | 0.47 |
| 0.20 | 710 | 651 | 410 | 454 | 221 | 443 | 1.11 | 0.50 |
| 0.25 | 772 | 689 | 398 | 429 | 233 | 416 | 1.08 | 0.56 |
| 0.30 | 675 | 597 | 281 | 336 | 179 | 316 | 1.19 | 0.57 |
| 0.40 | 939 | 823 | 402 | 440 | 274 | 415 | 1.10 | 0.66 |
| 0.55 | 950 | 947 | 418 | 460 | 246 | 438 | 1.10 | 0.56 |

Rates stay near 400-460 edges/s from PWM 490 to 950. That is implausible for a TT gearmotor (about 2 m/s at 5.1 mm/edge) and sits at the debounce ceiling (2 ms blind = 500 edges/s).

## 4. Encoder diagnostic runs (three runs combined)

Runs at v = 0.05 and 0.30 m/s, wheels lifted. Edge diagnostics (raw vs debounce-accepted) exist for runs 1-2 only (run 3: ST-LINK serial missing).

| Run | v | PWM L/R | FL | RL | FR | RR |
|---|---|---|---|---|---|---|
| 1 | 0.05 | 479/466 | 58 | 308 | 149 | 284 |
| 2 | 0.05 | 539/521 | 249 | 455 | 207 | 448 |
| 3 | 0.05 | 543/516 | 140 | 439 | 187 | 431 |
| mean | 0.05 | | 149 | 401 | 181 | 388 |
| 1 | 0.30 | 830/731 | 464 | 497 | 213 | 491 |
| 2 | 0.30 | 827/734 | 423 | 439 | 240 | 430 |
| 3 | 0.30 | 784/705 | 481 | 531 | 296 | 514 |
| mean | 0.30 | | 456 | 489 | 250 | 478 |

Raw vs accepted edges (runs 1+2):

| Ch | Raw | Accepted | Rejected | Accepted at 2-3 ms spacing |
|---|---|---|---|---|
| FL | 15,537 | 1,789 | 88% | 78% |
| FR | 47,700 | 3,650 | 92% | 94% |
| RL | 15,218 | 1,723 | 89% | 38% (real peak at 5-8 ms) |
| RR | 31,388 | 3,472 | 89% | 89% |

Idle (motors stopped): 0 raw edges on all four channels for 30 s.

### Held-wheel test (front-right wheel held, v = 0.05)
| Channel | Raw edges/s | Rejected |
|---|---|---|
| FL (held wheel) | 0-15 | 0% |
| FR | 700-1,190 | 69% |
| RL | 1,090-1,200 | 83% |
| RR | 470-760 | 62% |

The stalled wheel's encoder went quiet even though its motor was still driven, so PWM switching and supply ripple are not the cause. Noise appears only when a wheel rotates and was local to each wheel (FL stayed quiet next to three spinning motors). Brush-commutation noise and slot-edge chatter are both still possible.

### Mapping checks
- Spin pulse (`w = +0.5`): left side backward, right side forward = motor wiring correct.
- Front-right wheel held -> channel `FL` collapsed (9.6 edges/s). So the encoder labelled `FL` is on the front-right wheel.
- Front-left held (two tries): no channel collapsed. Mapping of the other three wheels is unresolved (noise masks the stall).
- Consequence: the ISR gives `FL`/`RL` the left side's direction sign. A mismatch gives wrong tick signs and wrong side pairing for any future speed loop.

## 5. Floor runs

### Straight, 2 s at 0.12 m/s (yaw by gyro)
| Condition | Run | Yaw change | PWM L/R |
|---|---|---|---|
| Original packs | 1 | -16.1 deg | 609/591 |
| | 2 | -5.7 deg | 611/589 |
| | 3 | -4.9 deg | 616/584 |
| | mean | -8.9 deg (right) | |
| Packs swapped | 1 | +0.1 deg | 617/583 |
| | 2 | +20.3 deg | 551/535 |
| | 3 | +3.0 deg | 602/564 |
| | 4 | -10.9 deg | 613/587 |
| | 5 | -4.3 deg | 613/587 |
| | 6 | +21.4 deg | 642/558 |
| | mean | +4.9 deg +/- ~12 | |

The operator confirmed the first condition veered right by eye. After the pack swap the operator reported it **still drifted slightly** (direction not recorded). The pack swap result is inconclusive: spread (+/-12 deg) is as large as the effect. Runs with very low `FL` ticks (13, 6) were the outliers, suggesting uneven start-up.

### Reverse, 2 s at -0.12 m/s
Yaw +1.0 deg, PWM -622/-587, ticks negative on all channels. **Operator observation: it veered slightly.** The gyro shows almost no yaw change (+1.0 deg), so the visible veer is small and may be a lateral offset or a small heading change the 2 s yaw integral understates.

### Turns (w = +/-0.8 rad/s, gyro yaw)
| Turn | Stop cmd at | Final | Coast | Time to cut | PWM L/R |
|---|---|---|---|---|---|
| Right | -86.0 | -115.0 | -29.0 | 1.63 s | +572/-530 |
| Left | +86.0 | +110.4 | +24.4 | 1.60 s | -593/+554 |
| Left | +66.8 | +86.0 | +19.2 | 1.4 s | -583/+548 |
| Right | -65.4 | -77.7 | -12.3 | 1.8 s | +472/-445 |
| Right 180 | -155.4 | -175.1 | -19.7 | 2.78 s | +512/-477 |

Turns are symmetric left/right; the dominant error is coasting after the stop, 12-29 deg, which varies with how hard the wheels were driven at the cut. **Operator observation (90 and 180 deg turns): it noticeably overshot after the stop**, which matches the gyro coast figures.

### Operator observations (summary)
| Run set | Observed |
|---|---|
| Straight 2 s, original packs | veered right |
| Straight 2 s, packs swapped | still drifted slightly (direction not recorded) |
| Reverse 2 s | veered slightly |
| 90 deg and 180 deg turns | noticeably overshot after stop |

The gyro and the operator agree on the turns and on the original-pack veer. For the reverse and swapped-pack straight runs the visible drift is small and not well captured by a 2 s yaw number.

## 6. Why left and right PWM differ for a straight command
*(2026-12-24 analysis at `trim_l` 1.35; superseded by `trim_l` 1.50 in `469bb57`, section 10. The mechanism, trim applied before the deadband, is unchanged.)*
`trim_l = 1.35` multiplies the left feedforward before the deadband. At v = -0.12: raw right = 207, raw left = 280. After the deadband (480 + raw x 0.495): right 582, left 619, plus a few PWM from the gyro loop = measured -587 / -622. The trim asks for 35% more but yields only ~6% more PWM at this speed. A `trim_l = 1.20` build exists but is **not flashed**.

## 7. Power note (important)
The rover uses **two separate 2S packs, one per motor side**. Pack voltage, internal resistance and connector quality directly change each side's speed, and a static trim cannot track discharge. Results (veer, turn time, coast) may depend on charge state. Pack voltages were not recorded with any run. Ground bonding between both packs, both H-bridges and the STM32 should be checked (possible link to encoder noise and the ST-LINK USB drops).

## 8. Open issues and recommended next steps
1. Record both pack voltages with every run; charge both fully and equal before tuning.
2. Separate motor EMI from slot chatter: spin a wheel by hand with motors off while counting raw edges (needs the saved diagnostic patch).
3. Hardware: 100 nF across each motor, shielded/separated encoder cables, Schmitt trigger or RC on encoder lines; check common ground.
4. Finish encoder-to-wheel mapping (front-left, rear-left, rear-right).
5. Firmware: ~~faster ramp-down, no kick on stop~~ done in `bbbf350` (section 10); a gyro-angle stop is still open; revisit `trim_l` after the packs are characterised.
6. Test script: stop on `yaw + gz * tau >= target` (tau about 0.4 s) to remove battery dependence.
7. Closed-loop wheel speed (design done, see design report) is deferred until the encoders are clean.

## 9. Git state (2026-12-24)
Pushed: `518aef1` (motor tuning), `3f7c373` (micro-ROS link fixes). `trim_l` stayed at **1.35**: a 1.20 build was prepared but never flashed and was discarded. Rationale: no run isolated the trim from the pack swap, the straight-run spread (+/-12 deg) was larger than any trim effect, and the veer direction changes with the packs. The edge-diagnostic patch was reverted. *Superseded by section 10.*

## 10. Update 2026-12-26

### 10.1 Firmware now on the board and in the repo
| Commit | Change | State |
|---|---|---|
| `bbbf350` | Fast, kick-free stop: when `target_v` and `target_w` are both ~0, each side ramps to 0 at `MOTOR_STOP_SLEW_STEP` = 300 PWM per 10 ms (950 to 0 in at most 4 steps), kickstart timers and gyro PID state cleared, PB5 stays enabled. Host tests added; two stale kickstart tests fixed. | pushed |
| `469bb57` (operator) | PB12..PB15 encoder inputs get the internal pull-up; `trim_l` 1.35 to **1.50**; gyro PID `KP` 90 to 140, `KI` 100 to 180, integral clamp 150 to 250, output clamp 200 to 300. | pushed; **flashed and verified by the operator** |
| `ec1de8d` | ESP32-CAM: HVGA 480x320, JPEG quality 22, vertical flip, no OV2640 `0x11` prescaler write, `?res=hvga`. | pushed |
| rover_ws `6cdf2ee`, `0d56bb9` | Low-latency MJPEG reader, no stale re-publish, cached ArUco detector, EKF `/motors/pwm_feedback` sensor-data QoS. | pushed |

On `469bb57` the operator reports a straight run of **-0.1 deg** yaw. That is one run, not repeated here. The effect of the encoder pull-ups on the edge noise in section 4 has **not** been re-measured.

### 10.2 Turn runs with the fast stop (`bbbf350`, `trim_l` 1.35, 75 deg cut, `w` = +/-0.8 rad/s)
These runs pre-date `469bb57`. Turn behaviour on `trim_l` 1.50 and the boosted PID has not been re-measured.

| Turn | Final yaw | Coast | Worst IMU gap | Note |
|---|---|---|---|---|
| Right | -86.5 deg | -9.3 deg | 123 ms | clean |
| Right | -88.5 deg | -12.7 deg | 102 ms | clean |
| Right | stalled near -52 to -59 deg, timed out | n/a | 463 ms | PWM held ~700 with no rotation for over 3 s; also a slow earlier run reached only -59 deg in 6 s |
| Right | -99.6 deg | -24.4 deg | 583 ms | PWM feedback dropped to [0,0] mid-turn (500 ms command watchdog) |
| Left | +89.4 deg | +14.0 deg | 213 ms | slow start, then smooth |
| Right (after reflash) | -91.2 deg | -15.4 deg | 72 ms | clean |
| Left (after reflash) | +93.1 deg | +17.5 deg | 115 ms | clean |

With a clean link the cut at 75 deg lands within about 5 deg of 90 deg on both sides, and left and right are symmetric (-91.2 / +93.1). Before the fix the same kind of cut produced a 12-29 deg coast. Bad runs line up with long IMU gaps (463-583 ms), i.e. the delayed gyro reading and the command watchdog, not the stop logic. The remaining coast (9-17 deg) is mostly the script's cut delay at 130-225 deg/s peak turn rate.

### 10.3 Link: single-hop Termux
The bridge `AGENT_IP` override was removed from the local `config.h`, so the ESP32 targets `WiFi.gatewayIP()` (the phone hotspot) on UDP 8888 where `micro_ros_agent udp4 --port 8888` runs in Termux. Bridge `[STATS]` after the session established: about 95 packets/s, `crc=0`, `ovf=0`, max loop gap 29-50 ms, RSSI -48 to -67 dBm, and `txFail` flat at 126 for the last ~16 s of a 40 s capture (the failures were during the post-reset reconnect). On the two-hop PC link `txFail` kept arriving in bursts (59 of 2,660, 2.2%).

IMU at the agent (`ros2 topic hz /imu/data_raw`, operator supplied): about 36.5 Hz, worst gap typically 0.2-0.3 s with one 0.632 s gap in ~25 s. The PC link measured 33-37 Hz with worst gaps 0.69-0.85 s and 2-8 gaps over 0.5 s per minute. The rate is unchanged at about 36.5 Hz against a nominal ~50 Hz, so that loss is not the second hop; the tail of the gaps is clearly better. 36.5 Hz is accepted for the EKF.

Radio tuning on the PC link was inconclusive and reverted (bridge is at the committed 19.5 dBm): 17 dBm gave 9 and 66 gaps over 200 ms in two otherwise identical runs, and forcing 802.11g/n only gave 53. Run-to-run variation exceeded any effect.

### 10.4 ESP32-CAM (`10.41.28.10`) and camera choice
- Throughput hypothesis: with a TCP send window of about 5.7 KB and a round trip of hundreds of ms, throughput is only about 10-30 KB/s, which matches fps 0.1-2. Frame size was about 8-10 KB at VGA q12.
- Firmware changes made one at a time (remove `0x11`; HVGA q22; XCLK 10 MHz) did not improve the link. Frames halved to about 4-5 KB but ping loss stayed 25-90% with a viewer attached. XCLK 10 MHz was reverted.
- Camera-off test (Wi-Fi only, no camera init): 5% loss, 203 ms average, 895 ms max, against gateway 0% / 32 ms and the rover bridge 10% / 85 ms. The board's radio is usable.
- With the camera firmware running, the camera's own `/health` fps swung between 20.7 and 0.9 within seconds while ping went to 13% loss and 691 ms. The camera can stream fast; the limit is a link that degrades in bursts. A stray viewer on another device was never identified, so none of the camera numbers are a clean idle test.
- **Decision:** the phone IP Webcam (`http://127.0.0.1:8080/video`, no Wi-Fi hop) is the primary camera for `rover_vision`; the ESP32-CAM stays optional (`esp32_cam_url` empty by default).

### 10.5 Open items after this update
1. Re-measure turns and several straight runs on `469bb57` (the one -0.1 deg run is not enough); record both pack voltages with each.
2. Measure the encoder edge rates again with the new pull-ups.
3. Keep the 3-4 s motor cutoff fail-safe (500 ms watchdog); long IMU gaps still trip it.
4. Identify the stray ESP32-CAM viewer and repeat the camera test with none attached.
5. Run `aruco_detector_node` on the phone and measure CPU in Termux (not yet done).
