# BMS Rate Bridge V5.4 • Setup and tuning

For Falcon BMS 4.38 and Sim Racing Studio on the same Windows x64 PC. The reference rig is a DOF Reality H3. Other motion systems may mix axes differently. The app reads BMS shared memory and supplies a separate SRS API game named **BMS Rate Bridge**. You can keep your native Falcon profile.

## Before starting

1. Switch off power to actuators and wind fans. Keep the PC on. Exit any older bridge from the Windows tray and leave Falcon closed.
2. Extract the complete Windows release into a new writable folder. The executable is unsigned. Obtain it from the [project releases](https://github.com/shi4stone/bms-rate-bridge/releases) and compare the ZIP's SHA-256 hash with the published checksum. PowerShell can calculate it with `Get-FileHash .\BMS-Rate-Bridge-v5.4-win-x64.zip`.
3. Open **BmsRateBridge-v5.4.exe**. A clean folder starts in **PREVIEW / UDP OFF**. To force preview in a folder with existing settings, hold Shift while starting or run `.\BmsRateBridge-v5.4.exe --preview`. Only one bridge can run at a time.
4. Try **Run offline demo**. The aircraft rolls through inverted, holds a bank and flies a loop. The demo sends no UDP. End the demo before attempting a live connection.

## Connect to SRS with hardware off

1. Start SRS before starting Falcon. Leave **Auto-start on launch** unchecked. In the bridge select **Start bridge** for this session. **AUTO / NEUTRAL** means the bridge is sending neutral data and waiting to activate automatically.
2. Confirm **API → BMS Rate Bridge** in SRS. Configure this profile separately from native Falcon BMS. Check the scale and strength settings below. Never assume a newly created SRS profile has these settings.
3. Start Falcon and enter the 3D cockpit at normal 1× simulation speed. Recheck the SRS game and vehicle. The bridge waits for fresh, stable data before fading into **SENDING CUES**. SRS receives local UDP packets on port 33001. The bridge has no acknowledgement of which input SRS selected.
4. With hardware still off, compare SRS telemetry with the bridge. In flight, check changing airspeed, gentle left and right banks and a small pitch input. The bridge displays true airspeed in knots and API speed in m/s. SRS may display km/h. A bank held after rolling should leave a much smaller lean than the aircraft's full bank angle.
5. Press **Hold neutral** and check that all outgoing values return to zero. The shortcut **Ctrl + Alt + F10** works only if the footer confirms registration. **Resume auto** restarts the flight checks. **Disconnect** or quitting may let SRS switch back to native Falcon motion.

If SRS stays on native Falcon, keep hardware off, close Falcon, restart SRS, start the bridge and confirm the API profile before relaunching Falcon. If the bridge stays in Preview, end any demo and select Start bridge. If it is waiting for BMS memory, check that BMS is running on this PC and the 3D cockpit is active. If it stays neutral, check for a pause, manual hold or unstable flight. Avoid testing with two telemetry senders.

## Match the scales

The following values describe the H3 preset in the bridge. They are telemetry ranges and model inputs. They do not specify physical seat angles or safe first-test intensities.

| SRS control | Reference | Corresponding bridge setting |
|---|---:|---|
| Roll Max Telemetry | 18 | Handling → SRS roll scale |
| Pitch Max Telemetry | 16 | Pitch → SRS pitch scale |
| Surge Max Telemetry, acceleration and braking | 1.0 each | V5.4 assumes this range for both directions |
| Pitch effect | 18 / 20 | SRS → Pitch effect |
| Surge acceleration effect | 15 / 20 | SRS → Surge acceleration |
| Surge braking effect | 5 / 20 | SRS → Surge braking |

Enter the strengths actually used in SRS. The bridge cannot read or change the SRS profile. If you reduce an SRS effect, update its matching field too. The model may compensate by asking for more input. Use **Airborne target** to reduce combined gear-up Pitch and Surge demand. Roll and other effects have their own controls. [SRS motion tuning](https://www.simracingstudio.com/motion-tuning) explains how effects, maximum telemetry and smoothing interact.

## First powered check

**Keep power off while configuring.** A software hold only controls this sender. Auto can resume after a pause. Start with low overall motion intensity and small individual effects in SRS. Reduce **Airborne target** well below the 100% default and leave peak sharing off. That target only covers airborne Pitch and Surge. It cannot limit the entire platform, ground cues, wind or native game output.

Follow the [DOF Reality movement test](https://dofreality.com/academy/start-here-set-up-your-platform/run-your-first-movement-test/) or your platform manufacturer's procedure. Test unoccupied first, keep the full motion envelope clear, keep a physical power cutoff accessible and use small inputs on one axis at a time. Stop for unexpected movement. Check direction and response before increasing intensity. Never use a mechanical stop as the calibration target.

## Tune by feel

- **Roll.** The default reaches full rate demand at 100°/s, with a 4° maximum bank lean, 45 ms rate filter and 700 ms return setting. These are cue settings. A continuous roll holds the same direction through inverted. Lowering SRS Max Telemetry makes it reach its limit sooner. A stronger Roll effect may increase tilt if the rig has room. Adjust one control at a time.
- **Pitch.** The adaptive mode uses flight path to avoid spending travel on a raised nose during level flight. The default steady climb request reaches 70% at 45° with a confirmed climb. Pitch rate and normal G contribute to quicker manoeuvres. Full pull and acceleration references are 4 G and 0.28 G.
- **Surge.** Airborne speed change drives the acceleration cue. The runway and gear-down calculations use forward force. The SRS tab estimates the signed combined demand. SRS filtering, axis mixing and mechanics determine actual motion.
- **Peak sharing.** Start **SRS → Run peak demo** in Preview and compare the same pass with sharing off and on. At the reference strengths a sustained +0.30 G acceleration can move from 75% to 100% estimated demand. A hard positive pull can move from 90% to 100%. A steady 45° climb stays near 70%. Sharing starts off.
- **Effects.** Yaw, lateral and forward force, heave, RPM and event gains can be adjusted separately. Gear, touchdown, bumps, weapon and damage cues depend on available BMS data. Some events share the heave and pitch channels. The app does not reproduce every native SRS effect.

Edit settings in Preview or after a manual hold has reached zero. **Save tuning** writes `BmsRateBridge-v5.4.ini` beside the executable. **Auto-start on launch** saves the settings and starts output immediately after confirmation. On future launches it can arm automatically. **Response → H3 flight** restores the full preset, including the 100% target. Recheck settings after a reset.

## Field observations

In a six-roll F-16 sequence both directions reached the ±18° input limit without a sign flip at inversion. During two separate banked turns, Roll and Pitch briefly weakened for about one to two seconds. A temporary gear or ground indication reproduced similar behaviour offline. The original ground flags were unavailable, so the cause is unresolved.

The SRS telemetry export reports incoming values. It cannot establish actuator positions or actual seat tilt. If you encounter a problem, note the bridge version, SRS profile name, flight phase, gear state, bridge status and time of the event. Remove personal data before sharing diagnostics.

## Stop or remove

Hold neutral, verify zero output and switch off motion and wind hardware before disconnecting. Exit from the tray. To return to native Falcon, confirm the native profile in SRS with hardware power off. The portable app needs no uninstaller. Its local folder contains the executable and any saved tuning.

Project and source code · https://github.com/shi4stone/bms-rate-bridge
