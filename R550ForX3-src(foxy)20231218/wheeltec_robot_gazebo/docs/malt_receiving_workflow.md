# Malt Receiving Workflow

## Mission Definition

This project models a **spent-grain receiving robot**, not an in-tank scraping robot.

The filter tank has its own scraper and automatic discharge mechanism. The robot's job
is to position a receiving container at the discharge outlet, coordinate with the
filter system, collect the discharged grain, and then transport it through cooling,
packaging, and recovery steps.

## Target Process

1. Navigate to the discharge outlet.
2. Align the receiving hopper / bagged bin with the outlet.
3. Handshake with the filter system.
4. Open the outlet.
5. Start automatic discharge.
6. Redistribute the load so grain falls evenly into the receiving container.
7. Stop discharge and close the outlet.
8. Move the filled container to the cooling / waiting area.
9. Wait until the grain cools to the target temperature, then package it.
10. Move the packaged grain to the recovery area.

## Mapping To Current State Machine

The current implementation in
[`src/malt_task_state_machine.py`](../src/malt_task_state_machine.py)
keeps the existing state names for compatibility, but their intent is:

- `NAV_TO_PORT`: approach the discharge outlet staging pose.
- `ALIGNING`: use dual range sensors to align the receiving hopper with the outlet.
- `HANDSHAKE`: confirm robot-to-filter-system workflow readiness.
- `OPEN_HATCH`: command the outlet to open.
- `START_DISCHARGE`: command automatic discharge to begin.
- `LEVELING`: distribute the falling grain within the receiving hopper.
- `STOP_DISCHARGE`: command automatic discharge to stop.
- `CLOSE_HATCH`: close the outlet.
- `MOVE_TO_COOLING`: move the loaded hopper to the cooling area.
- `COOLING_WAIT`: wait for cooling to finish or mock timeout to elapse.
- `PACKAGING`: package the cooled grain.
- `MOVE_TO_RECOVERY`: move the packaged grain to the recovery area.

## Current Motion Assumption During Discharge

The current robot base is modeled as a **diff-drive** platform.

That means the "left/right redistribution" step is currently approximated with a
gentle forward zig-zag motion during `LEVELING`. If true sideways motion is required,
one of these must be added later:

- a holonomic base,
- a lateral slide / moving hopper mechanism,
- or a different end-effector for load distribution.

## Vision Leveling Option (V1)

A V1 option is now available to guide `LEVELING` by depth-derived hopper signals.

- Enable with launch arg: `use_vision_leveling:=true`
- State machine publishes:
  - `/malt_leveling_enable` (`std_msgs/Bool`)
- Vision leveling controller subscribes:
  - `/hopper/peak_x` (`std_msgs/Float32`) lateral pile offset (left negative, right positive)
  - `/hopper/peak_h` (`std_msgs/Float32`) pile peak height
  - `/hopper/fill_ratio` (`std_msgs/Float32`) normalized fill ratio
- Controller outputs:
  - `/cmd_vel`

When vision leveling is disabled or unavailable, the system falls back to the existing
timer-based fore-aft redistribution behavior.

## Current V0 Assumptions

- Filter-side commands use `Trigger` services:
  - `/open_hatch`
  - `/close_hatch`
  - `/start_discharge`
  - `/stop_discharge`
- The state machine publishes a startup `READY` event and periodic `HEARTBEAT`
  messages on `/malt_task_event` for runtime visibility.
- `/malt_task_start` is subscribed with transient-local durability so one-shot
  CLI start commands are less likely to be lost during startup races.
- Cooling, packaging, and recovery moves are still orchestration-first in V0.
- Cooling may use real temperature data or a mock wait timer in simulation.

## Practical Rule For Future Changes

Any future logic should preserve this principle:

**The robot receives and transports discharged grain; it does not enter the filter tank
to scrape or excavate grain from inside the vessel.**
