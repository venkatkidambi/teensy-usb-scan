# Teensy Panel user guide

Use Teensy Panel to move a Xeryon actuator, monitor force, control a wired plunger and record experiments on a Teensy 4.1. The desktop app runs on Windows and macOS. The Teensy handles motion timing and recording.

**First visit?** [Install the app](#install-and-connect), then choose **Preview demo** to explore the controls without hardware. For a run, choose [Quasi-static](#quasi-static-experiments) for steps and holds or [Sinusoidal](#sinusoidal-experiments) for periodic motion.

[![Demo status, four workspace tabs and separate encoder and target positions](images/console.png)](images/console.png)

*Select any screenshot to enlarge it. Console and setup screens use demo mode. Example settings illustrate the controls and do not establish safe travel or speed for your rig.*

## Install and connect

Download a build from the [Teensy Panel releases site](https://venkatkidambi.github.io/teensy-panel-releases/) or [GitHub Releases](https://github.com/venkatkidambi/teensy-panel-releases/releases). Choose Stable for regular use when available. Nightly contains development changes. The channels install separately and update independently. Only one app can use a board at a time.

| Computer | Installer filename | Installation |
| --- | --- | --- |
| Windows 10 or 11, x64 | `x86_64-pc-windows-msvc-…setup.exe` | Run setup. WebView2 is included. |
| Apple Silicon Mac, macOS 12+ | `aarch64-apple-darwin-….dmg` | Open the disk image and drag the app to Applications. |
| Intel Mac, macOS 12+ | `x86_64-apple-darwin-….dmg` | Open the disk image and drag the app to Applications. |

On a Mac, **About This Mac** identifies the chip or processor. If the OS warns about an unsigned or unnotarized build, check the release source and your organization's software policy. Compare the installer's SHA-256 digest with its entry in `SHA256SUMS.txt` when supplied. The package includes calibration, matching firmware and a flasher. No development tools are required.

### Connect an equipped rig

1. Check the stage reference, available travel, load and controller limits. The panel does not automatically home the stage. Identify how to stop the rig independently if communication fails.
2. Connect the Xeryon Actuator directly to the Teensy's USB2 host connection. Connect the Teensy's primary USB port (USB1) to the computer with a data cable. Close serial monitors, other panel instances and loaders.
3. For a new board or incompatible firmware, follow [Install bundled firmware](#install-bundled-firmware). Otherwise open the app, leave demo mode with **Exit demo**, if needed, and click **Refresh**.
4. Select the board's **USB serial port** and click **Connect Teensy**. Verify the Teensy is online. Check Xeryon and LPS status separately. Look for fresh encoder and force readings before a run.
5. Open **Bench console**. Compare **Encoder position** with **Target position** and review **Controller status**. Resolve unexpected flags or stale readings before commanding motion.

### Install bundled firmware

**Flashing resets the board.** Save results and resolve any active experiment or pending transfer first. Leave demo mode. Connect only the Teensy 4.1 intended for programming.

1. Stop the rig and close other serial tools and Teensy loaders.
2. Expand **App & firmware** near the bottom of the window. Check the included firmware version and tick the confirmation after stopping the rig and saving data.
3. Click **Install bundled firmware**. The app disconnects its serial session. Press the board's **Program** button when prompted.
4. Keep USB connected until the app reports completion. Allow up to three minutes. Wait for restart, click **Refresh**, select the port and click **Connect Teensy**.
5. Recheck the plunger limits and force baseline. Both reset on restart.

For a desktop update, choose **Check for app updates**. If a version is available, save results, stop the rig, tick the confirmation and choose **Install app update & restart**. The app stays on its channel. Updating the app leaves the board unchanged. Repeat the firmware procedure separately to install the matching build.

## Bench console

The live display updates at 10 Hz and shows the last 60 seconds. Experiment recording runs separately at 100 Hz. Compare the solid encoder trace with the dashed target to see how closely the measured position follows the command.

[![Simulated encoder and target traces above the averaged and instantaneous LPS force traces](images/traces.png)](images/traces.png)

### Set a force reference

With the sensor at the intended reference load, wait for stable readings and click **Zero force (tare)**. The panel uses the fresh 16-sample average as the baseline. Open **Raw sensor counts** to inspect the underlying readings. Negative force indicates a reading below the baseline.

Each accepted experiment start takes a new baseline **before** the predelay or initial approach. All cycles of a quasi-static run share it. Each frequency in a sweep starts a separate run. Set the desired reference conditions before starting, especially when the initial approach changes the load. Later manual taring leaves recorded data unchanged.

### Move the actuator or plunger

| Control | What to enter | What to check |
| --- | --- | --- |
| **Xeryon movement** | Positive relative travel in µm. Enter an integer speed in µm/s or leave it blank to use the controller setting. | **Up (+)** increases encoder position. **Down (−)** decreases it. Travel rounds to 0.078 µm per count. Verify the measured position after the move. |
| **Plunger motor** | Travel in µm and **PWM drive** from 1 to 255. PWM sets drive level. It does not specify a calibrated speed. | **Up** increases the potentiometer reading. Use **Zero position** only while stopped to reset the relative position reading. |
| **Position limits** | While stopped, set whole percentages with 0 ≤ minimum < maximum ≤ 100 and click **Apply limits**. | The plunger stops driving at a bound and permits travel back inward. Allow for coast. Limits survive serial reconnects and reset to 30–75% on reboot. |

[![Disabled demo movement controls with the plunger position limits expanded](images/manual.png)](images/manual.png)

For manual movement use **Stop Xeryon** or **Stop plunger**. For an experiment use **Abort experiment**. Confirm motion has actually stopped. A USB stop request can fail if the actuator link is lost. **Pause stream** only pauses display updates.

## Quasi-static experiments

Choose **Quasi-static** to move through a series of positions, holding at each one. Save previous results before starting. Check both the approach and the complete return path against the rig's available travel.

1. Set **Start position** in µm in the current encoder reference, or click **Use current** with fresh feedback. This is the position before step one.
2. Enter **Signed step** (at least 0.078 µm in magnitude), **Number of steps**, positive **Hold time** in seconds and a positive integer **Actuator speed** in µm/s. A negative step moves toward lower positions.
3. Set **Initial predelay** for a single wait before initial positioning. Set **Experiment cycles** to repeat the whole sequence. Between cycles the stage returns to the start and then observes **Wait between cycles**.
4. Select **Return to start after final cycle** if required. Otherwise the final hold ends at the last step. There is no wait after the final cycle.
5. Review **Motion planner**. Click **Start experiment** for immediate start, or use the [ZEN file trigger](#start-from-a-zen-image). Watch the status until transfer finishes.

[![Two cycles of three positive steps with the final return selected and calculator timings applied](images/steps.png)](images/steps.png)

**Worked example.** Starting at 0 µm with a +1 µm step gives nominal holds at 1, 2 and 3 µm. Two cycles give six holds. With final return selected, the stage returns to 0 µm twice. Individual targets round to encoder counts. The planner shows estimates, and the initial approach may be omitted when fresh position is unavailable.

Recording starts after initial positioning. Each hold begins after confirmed arrival. Recording continues through the inter-cycle wait. The controller can take longer than the preview because of setup, acceleration and settling. Aborting a run cancels the planned return.

## Plan Zeiss ZEN acquisitions

The quasi-static planner can estimate when a stack fits into a stationary period. You can use the planner independently of the file trigger. Enter the acquisition settings in ZEN yourself.

### Calculate a schedule

1. Set the motion geometry, speed and cycle count first. Expand **Experiment calculator** under **Motion planner**.
2. Enter the measured **Z-stack acquisition time** and the minimum **Buffer before and after each stack**, both in seconds. Click **Calculate timings**.
3. Review the suggested interval, count, first-stack delay, predelay, hold and cycle wait. Click **Apply suggested timings** to update the panel fields and overlay. This action leaves the experiment idle.
4. Copy the interval, count and first-stack delay into the ZEN acquisition plan. Check the preview again after any change to travel, starting position or timing.

[![Calculator suggesting eight acquisitions at 44-second intervals for 40-second stacks with a one-second minimum buffer](images/calculator.png)](images/calculator.png)

For the example above, eight stacks cover one predelay, six holds and one wait between cycles. The final return adds no stack. The first stack occurs before experiment recording begins. The calculator uses whole-second suggestions and allows additional time for return travel and rounding.

[![Motion planner with purple acquisition bands over the predelay, six holds and the wait between cycles](images/planner.png)](images/planner.png)

To plan manually, check **Show ZEN z-stack timing**. The interval runs from one stack start to the next. A 40 s stack at a 44 s interval leaves 4 s between stacks. **First-stack delay from START** shifts the bands relative to acceptance of the experiment. Inspect the purple bands for overlap with movement. The overlay alone changes neither motion nor ZEN.

### Start from a ZEN image

In **Quasi-static** or **Sinusoidal**, enable **Link to Zeiss ZEN** and choose the exact image save folder with **Browse…**. Click **Wait for ZEN image** and wait for the panel to confirm it is watching. Then have ZEN create a uniquely named `.czi` file there.

- The app checks about every 100 ms. A new filename, including a rename into the folder, qualifies. The extension is case-insensitive. Existing names, edits to existing files and subfolders are ignored.
- Motion can begin while the image is still being written. File visibility, scheduling and serial traffic introduce latency. Verify timing experimentally if alignment matters.
- One trigger starts one run or the entire sweep. Keep the app open and connected. **Abort experiment**, a disconnect or a folder read error cancels the wait. Arm again for the next experiment.

## Sinusoidal experiments

Set **Center position**, **Amplitude**, **Frequency** and **Number of cycles**. Amplitude is center-to-peak, at least 0.078 µm. Check both extrema and the approach path. For example, a center of 0 µm and amplitude of 1 µm span −1 to +1 µm, a 2 µm peak-to-peak excursion.

The stage approaches center minus amplitude and waits for arrival. The requested motion follows `x(t) = center − A cos(2πft)`. After the last cycle the controller requests a stop at the low endpoint. There is no return to center. Check actual tracking in the recorded position plot.

| Control method | How it drives the actuator |
| --- | --- |
| **Displacement** | Default. Sends successive position targets on the encoder grid. |
| **Velocity** | Commands speed and direction. Position error can accumulate. |
| **Velocity + position correction** | Adds a bounded correction from encoder feedback. Stale or invalid feedback can stop the run. |

Use these serial modes with the matching firmware. GPIO pulse control is unavailable. Frequency must be 0.1–10 Hz and peak speed `2π × amplitude (µm) × frequency (Hz)` must be at most 780 µm/s. Both velocity modes also require at least 1 µm/s peak speed. These software limits do not guarantee that a particular load will track the waveform.

### Run a frequency sweep

Enable **Frequency sweep** and enter 1–100 frequencies separated by commas or spaces, with up to three decimal places. For example, `0.5, 1, 2` runs three experiments in that order. Check peak speed at each frequency. Center, amplitude, control method and cycle count stay fixed.

[![Sinusoidal setup with the sweep frequency list and optional ZEN folder controls enabled](images/sweep.png)](images/sweep.png)

Leave **Link to Zeiss ZEN** unchecked for **Start experiment**. With the link enabled as shown, choose a folder and use **Wait for ZEN image**. Keep the app connected. Each run downloads and releases the hardware before the next begins. An abort, fault or disconnect cancels the remaining frequencies.

## Review and save results

**Save each run before closing the app or starting a new experiment.** The first verified dataset of a new experiment replaces the previous results. Runs within a sweep stay together in memory.

1. Wait for the transfer to finish. Live telemetry pauses while the experiment owns the hardware. The panel verifies sample counts and a checksum before acknowledging the data.
2. Open **Experiment Data**. For a sweep, select a **Recorded run**. Check the outcome, sample count and elapsed time. Expand **Run details** for the reason, missed samples, logging lateness and available timing diagnostics. A verified transfer can contain a partial or faulted run.
3. Click **Save CSV**, choose a destination and confirm the saved path. Repeat for **each** sweep run, using distinct filenames. Keep the original CSV for its metadata.
4. Use **Save PNG** beside a plot to export that figure. For sweep phase, choose milliseconds, degrees or radians before saving.

[![Synthetic 2 Hz example with the run selector, CSV export and measured position points against the command](images/results.png)](images/results.png)

*Both results screenshots use synthetic signals rendered by the panel. They illustrate how to read the plots and do not measure rig performance.*

### Interpret the plots

**Actuator position** plots distinct encoder reports at the time the Teensy's USB host received them. The line shows the commanded trajectory. **LPS force** uses the recording time and the run's own baseline. A logged waveform excursion reports how far observed readings went beyond the rounded endpoints. Motion between readings can go unobserved.

[![Synthetic sweep with the selected point ringed and phase and amplitude fits for that run](images/phase.png)](images/phase.png)

For a sinusoid, **Phase delays** compares command to position, then position to force. Positive delay means the second signal lags. The sweep graph shows the second comparison. The ring marks the selected run. Signed delay wraps to half a period in either direction (±180°). At 2 Hz a 90° lag corresponds to 125 ms.

The fits use the waveform portion only. A higher R² means closer agreement with a sinusoid. Too few samples, large gaps or a poor fit can leave a result unavailable. **Amplitude accuracy** divides fitted position amplitude by fitted command amplitude. A pure time delay alone does not reduce that ratio. Sampling, motion and transport all affect delay. The panel applies no controller clock or USB latency correction.

### Read the CSV

Use a CSV-aware reader. The first row contains `metadata` and a quoted JSON field with configuration, outcome, diagnostics and calibration. The **second row** contains column names. For a spreadsheet, import from row two and keep the metadata separately. A 100 Hz log can include repeated feedback values.

| Columns | Meaning |
| --- | --- |
| `time_s`, `position_um`, `target_um` | Recording time in seconds, measured encoder position and target in µm. |
| `epos_counts`, `target_counts`, `stat` | Encoder and target counts, plus the controller status word. Multiply position counts by 0.078 for µm. |
| `pressure_raw`, `force_n`, `force_mn`, `force_extrapolated` | Raw LPS counts, force in N and mN, and whether counts fall outside the calibration range. Extrapolated values are retained. |
| `epos_age_ms`, `pressure_age_ms`, `stat_age_ms` | Age of each reading at the logged sample, in milliseconds. |
| `epos_generation`, `pressure_generation`, `epos_new`, `pressure_new` | Publication counters and flags. A flag of 1 marks the first row or a changed generation, even when the numeric value repeats. |
| `epos_host_receipt_s`, `epos_timestamp_source` | Recording time minus encoder age in seconds, and the source label `host_receipt_ms`. A receipt before recording can have a negative time. |
| `controller_ticks`, `controller_age_ms`, `controller_host_receipt_s` | Independent controller TIME report in 0.1 ms ticks, its age and its receipt time when available. |
| `epos_controller_time_s` | Intentionally empty because the relationship between TIME and encoder acquisition is unverified. |

For tared runs, force in newtons equals the calibration slope times `(pressure_raw − force_tare_raw)`. Older datasets without a baseline use slope times raw counts plus intercept. Use the calibration stored in the file when reprocessing it.

## Stop and recover

**Do not rely on disconnecting the PC to stop motion.** Use **Abort experiment** during a run. Check the rig and the acknowledgement. If the command was not acknowledged, motion may continue. Follow the rig's independent stop procedure if needed. Reconnect and retry the abort if the run is still active.

| Event | Expected behavior and next step |
| --- | --- |
| PC link lost during quasi-static motion | The Teensy can continue autonomously until completion or until its remaining buffer fills. Reconnect promptly in the same running app. |
| PC USB disconnect during sinusoidal motion | Firmware requests a stop and retains partial data. A stalled app alone does not guarantee a USB disconnect. |
| Actuator USB link lost | Motion faults and the board retains available data. USB stop delivery is uncertain. Verify the physical state before restoring the link. |
| Abort or fault | No automatic return to the starting position. Wait for retained samples to transfer, inspect the outcome and save the partial run. |

Keep the Teensy powered and the same app process open during recovery when safe. Reconnect to the primary port. The panel checks for an active run or retained data before returning to normal controls. Batches already acknowledged may exist only in desktop memory. Restarting the app, rebooting the board or flashing firmware can prevent recovery.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| No ports or connection fails | Exit demo, use a USB data cable on the primary port, close other serial clients and click **Refresh**. Confirm the chosen board and firmware. |
| Teensy online, actuator offline | Inspect the separate USB2 host connection and controller status. With motion stopped, reconnect the actuator if enumeration failed. |
| **Zero force (tare)** unavailable | Wait for valid, fresh LPS readings and any pending request or experiment to finish. Resume the display stream. Check the sensor status and error count. |
| Start disabled | Read the reason beside the button. Exit demo, connect, resolve any previous transfer and check firmware compatibility. For **Use current**, wait for fresh position feedback. |
| Start rejected | Check units, nonzero step or amplitude, positive counts, integer speed for steps, total duration and peak speed at every sweep frequency. Read the reported error before retrying. |
| ZEN wait never starts motion | Verify the watched folder and access permissions. After arming, use a new filename directly in that folder. Check for a cancelled wait before retrying. |
| No CSV or plot export | Wait for the run or sweep and transfer to finish. Select a retained run and a writable destination. A cancelled save leaves the dataset in memory. |
| Update controls disabled | Exit demo and resolve active or interrupted runs. Check the preparation box for installation. Development builds may lack a bundled flasher or updater. |

For connection problems, expand **Connection diagnostics** on **Bench console**. Use **Ping** for round-trip time and **Read snapshot** for a single update while idle. Check the **Activity log** (last 100 events). Record the app channel and version, operating system, exact message, selected mode and run settings when reporting a problem. Preserve the original CSV if available.
