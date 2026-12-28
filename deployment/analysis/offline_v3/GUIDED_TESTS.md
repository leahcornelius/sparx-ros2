# Guided SparX trials

## Reliable recorder update

Live field.py now requests RELIABLE from both sensor publishers. Both advertised that policy on 28 December. If a publisher switches to best effort, discovery may no longer supply samples. The existing lab_node.py rehearsal still models the earlier best-effort configuration. Use the physical delivery.json for observed callback arrival and header gap maxima. Arrival uses the local monotonic clock and header gaps use the message clock. Neither is a one-way network latency.

After startup, silence exceeding one second permanently fails the session but the recorder keeps collecting until its original deadline so recoveries remain visible. Discovery timeout remains 15 seconds. Diagnostic gap thresholds of 25 ms IMU and 150 ms scan are separate from acquisition limits of 50 and 250 ms. Invalid beam durations or sweeps over 120 ms block midpoint analysis. Reliable01 predates the lower diagnostic thresholds. Its scan at zero-based index 160 reported 194.98 ms duration. Preserve its exclusion.

For a matched stationary control, use the control step with the same options as chair. It records 120 seconds with nobody moving. New sessions also hold arrivals.csv and health.csv, read by stall_report.py.

For the supervised chair trial, use the chair step with --power psu --ready isolated. This records a stationary base for 120 seconds with padding around a 90-second observer sequence. Wait for streams-ready before cueing the user. Use a separate stopwatch and allow for chat delay. Do not start without the observer ready. Ignore generic stationary prompts for the chair itself. SparX must remain still. Log the observer's timing independently.

Tell me **“I'm ready for the SparX stationary test”** in this chat before power-up. I'll check the local software and guide one trial at a time. You won't need to copy commands, find bag paths or edit JSON. Nothing monitors for power-up in the background.

## What you do

1. Tell me which supply you're using, whether you're starting cold, and whether propulsion is physically isolated using the established procedure. Keep SparX stationary. Identify any external camera or reference marks you have. See the [physical plan](POWER_UP_PLAN.md) for setup.
2. Start any independent video before powering up. Tell me when sensors are available and you're ready to record. For a genuine cold start we can use the five-minute recording first. The 60-second practice run warms the sensors.
3. Keep the base and surrounding scene still until I confirm recording has ended. Tell me about any bumps or interruptions. Save the original video if used.
4. Tell me whether the base stayed still and how you checked. Give actual measurements and their uncertainty if available. Unknown reference values stay blank. We'll decide whether the next useful trial is a repeat, the warm comparison or another day.
5. Leave motion trials for separate commissioning. You stay in control of physical actions and timing. Chat updates may be delayed. Use a local timer and observer for moving trials.

## What I handle

I'll check dependencies and available space, use one fresh run ID for each attempt, record only the three sensor streams through the existing live recorder, follow discovery and counts, check acquisition quality and verify file hashes. As soon as capture succeeds the runner launches analysis in a separate offline process, rebuilds RF2O, tests calibration, compares timing and held-out map scores and produces a report. I'll explain warnings, enter your observations and rerun comparisons. There's no motor interface, service installation or automatic next capture. Independent measurements still need physical evidence. The routine comparison does not launch SLAM or decode video.

## Operator notes for continuing this chat

Start with the WSL Ubuntu-24.04 source at `~/sparx-ab/deployment/analysis/offline_v3`. Work in this folder. The Windows folder is a synchronized companion copy of the source. No need to change the user's shell configuration. Check status before starting. Do not run another RF2O or SLAM job during a guided run.

```bash
python3 -B guide.py status
python3 -B guide.py check
```

Only a requested and physically ready live trial uses a fresh configured **interactive** WSL sensor shell with the existing 42/SUBNET Cyclone settings. Do not source offline_env.bash in the live shell. The following are examples for the operator after confirming the corresponding physical setup. Choose one run at a time. Never treat these examples as standing permission to capture.

```bash
python3 -B guide.py capture P00 practice --live42 --power psu --ready isolated --surface desk --note "60 s practice"
python3 -B guide.py capture P01-cold cold --live42 --power psu --ready isolated --surface desk --pair P01 --note "Video P01-cold, log actual power-on time"
python3 -B guide.py capture P01-warm warm --live42 --power psu --ready isolated --surface desk --pair P01 --note "Video P01-warm, log actual minutes powered"
```

Use the real supply and conditions. Flags document readiness reported by the operator. They cannot verify isolation or commissioning. Available steps include practice (60 s), cold, warm and parked (300 s), startup, cw, ccw and straight (90 s), creep (120 s) and loop (180 s). Only parked steps accept PSU. The fixture steps startup and creep require battery with isolated propulsion and the fixture readiness flag. Other moving steps require battery and commissioned readiness. Use `--thermal`, `--speed`, `--surface` and `--pair` to record conditions. Log direction, external files, startup delay and other details in the note. Reference the physical plan for timing and independent measurements.

**During capture** poll the active process and inspect `guide.py status` and the run's latest log as necessary. Do not send live commands through an offline shell. A started recorder does not mean streams are ready. Wait for streams-ready. Discovery has a 15-second timeout. The recorder closes on prolonged sensor silence. Give the user a prompt when the recording stage finishes, then read the analysis. Never use chat as a real-time motion or safety signal.

**After capture** the following commands are offline. Provide evidence only as observed. The first example labels verified stillness without inventing a numeric accuracy reference. If the user supplies a justified angular bound, adding `--angle-unc` to `--still` supplies a zero-change reference at that uncertainty. A sample measured turn is shown only for syntax. Endpoints must correspond to the printed measurement windows.

```bash
python3 -B guide.py evidence P01-cold --still --source "Independent check of both fixed markers throughout"
python3 -B guide.py evidence T01-cw --source "Example video T01" --angle -358.4 --angle-unc 0.4 --forward 0.012 --lateral -0.005 --xy-unc 0.004 --motion '[[0,17,"still"],[18,65,"moving"],[66,88,"still"]]'
python3 -B guide.py compare P01-cold P01-warm
```

Each evidence command creates a revision. A new numeric reference replaces the previous numeric fields, so supply all known measurements together. The optional `--trajectory` accepts the synchronized CSV described in POWER_UP_PLAN.md. Read sessions.json for fallback, eligibility, position errors and any exclusion reasons. Use summary.json for matched endpoint comparisons. Only pair compatible trials. Missing or unverified rest requires review even when the software reports eligible.

**Recovery** — `python3 -B guide.py resume P01-cold` retries offline processing only. A missing verified capture stops it. Partial sessions and logs are retained. Never use a new live capture just to fix analysis. Reconcile the saved folder first. Each comparison writes to a fresh report directory. The file lock prevents concurrent guided commands except status.

| Location under ~/sparx-data | Contents |
|---|---|
| field/ | Original live sensor sessions, only after actual capture |
| guided/runs/ID/ | Run metadata, UTC events, logs, verified bag reference, sheet and revisions |
| guided/reports/ | Markdown reports, manifests, sessions, paired summaries and tracks |
| analysis/ | Rehearsals and individual RF2O analyses |

**Offline validation.** Run `python3 -B guide.py rehearse UNIQUE-ID` to copy and analyze the old parked recording. Rehearsals are segregated from physical evidence. The recorded transport check also passed a separate domain-71 ROS publisher/subscriber replay through this workflow. It did not exercise live discovery or hardware. See the [sample report](evidence/guided/report.md).
