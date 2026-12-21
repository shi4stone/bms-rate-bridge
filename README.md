# BMS Rate Bridge

Fly through inverted rolls in Falcon BMS without a sudden seat reversal at the bank-angle wrap. This Windows utility reads BMS shared memory and sends motion cues to Sim Racing Studio (SRS) on the same PC. It was developed with **Falcon BMS 4.38, SRS and a DOF Reality H3**.

**[Download V5.4 for Windows x64](https://github.com/shi4stone/bms-rate-bridge/releases/download/v5.4/BMS-Rate-Bridge-v5.4-win-x64.zip)** · [Setup and tuning guide](GUIDE.md) · [Release notes and checksums](https://github.com/shi4stone/bms-rate-bridge/releases/tag/v5.4)

The Windows ZIP contains the portable, unsigned executable and a plain-text guide. GitHub’s **Code → Download ZIP** contains the source tree. No installer, account or profile import is required by the bridge.

## Try it without motion

1. Switch off power to motion and wind hardware. Exit any older bridge from the system tray.
2. Extract the Windows ZIP into a new writable folder. Open **BmsRateBridge-v5.4.exe**. Confirm **PREVIEW / UDP OFF**. To override a previously saved automatic start, hold Shift while launching or use `--preview`.
3. Try **Run offline demo** for rolls and a loop, **Pitch → Run pitch demo** for climbs, or **SRS → Run peak demo** for hard pulls and acceleration.
4. Read the [hardware-off connection checks](GUIDE.md#connect-to-srs-with-hardware-off) before selecting **Start bridge**. That button enables automatic output once flight data is stable. Output can resume after a pause.

![BMS Rate Bridge in Preview with UDP off and the SRS strength controls visible](docs/preview.png)

## What changes in flight

- **Roll** follows body roll rate with an adjustable lean in a held bank and a progressive return toward centre. A continuous roll can hold one tilt for several revolutions.
- **Pitch** combines pitch rate, normal G and a sustained climb cue. Near level flight, forward acceleration can use more of the available range through Surge.
- **V5.4** uses the SRS Pitch and Surge strengths you enter to estimate their combined demand. Optional peak sharing lets one cue use spare capacity in the other.
- **Other channels** include true airspeed, engine RPM, yaw, sway and heave. Some events, including touchdown, store releases and hits, add short pulses when BMS supplies the corresponding data.

The bridge reads BMS data without writing it and sends SRS API v102 packets to `127.0.0.1:33001` at a nominal 50 Hz. It never edits your SRS profiles. **Input degrees and mix percentages do not measure seat travel.**

## Limits worth knowing

SRS can select native Falcon telemetry instead of the API stream. Always check **API → BMS Rate Bridge** after entering the cockpit. Disconnecting the bridge can restore native motion. A software hold only affects this stream. Keep a physical power cutoff accessible.

During flight evaluation, two brief reductions in Roll and Pitch occurred in banked turns. Simulating a gear or ground transition produced similar dips. The original flags were unavailable, so the cause remains open. See [field observations](GUIDE.md#field-observations).

## Build and test from source

Use 64-bit Windows with Windows PowerShell and the .NET Framework 4.x compiler at `%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe`. Run these commands in a fresh checkout. The build writes the executable in the repository root.

```powershell
.\Source\Build.ps1
.\Source\Test.ps1 -Cadence
```

The tests compile a separate offline program, exercise the Windows Forms controls and use synthetic shared memory and private loopback ports above 49151. They reject the normal SRS destination. Run them in a Windows desktop session. The last line names a temporary directory containing the results. Omit `-Cadence` for the shorter suite.

This independent community project is unaffiliated with Falcon BMS, Sim Racing Studio and DOF Reality. Those products are separate downloads.
