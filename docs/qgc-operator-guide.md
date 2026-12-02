# QGroundControl autonomous mission controls

Use stock **QGC 5.1.5** with the compatible #139 bridge and #141 destination importer. Rehearse in PX4 SITL first. **The inspected #139 bridge does not include #141; do not start a flight using this destination workflow until #141 is installed and validated.**

## Load the controls

1. In Application Settings, set the application load/save path to a folder on the T9 drive, such as `E:\LiDRON\QGroundControl`. Copy `integration/qgc/LiDRON-Actions.json` into its `MavlinkActions` subfolder.
2. Open Application Settings > Fly View > MAVLink Actions. Select `LiDRON-Actions.json` under **Fly View Actions**. Reopen settings or restart QGC if the file is absent.
3. Connect to the simulated vehicle. In Fly View > Actions, find **Check, Start, Pause, Resume, Abort**. Select by full label; menu positions change in flight. In Analyze Tools > MAVLink Inspector, verify bridge component **192**, a heartbeat at about 1 Hz, and fresh `LIDRON_STATE:` messages. If absent, restore the bridge connection before proceeding.

## Upload the destination

Open **Plan View**, create a plan with ordinary waypoints, and place the **last waypoint** at the intended destination. Press **Upload** and wait for successful completion. Saving a plan locally does not upload it. If you change the destination, upload again before Start. With #141, Start rereads the uploaded plan and selects its last waypoint; autonomy uses its configured cruise height and ignores plan altitudes. Uploading alone does not start flight.

## Use the custom actions

| Action | What to expect |
| --- | --- |
| **Check** | Inspect all reported preflight failures. Check does not start flight or authorize a later Start. |
| **Start** | From IDLE, COMPLETE, or ABORT, start a new mission. The bridge automatically runs a fresh preflight and proceeds only if it passes; no separate Check or timed button sequence is needed. |
| **Pause** | Hold an active mission. Confirm `LIDRON_STATE:HOLD`. |
| **Resume** | Continue from HOLD. Confirm navigation resumes; health and obstacle checks can keep the mission in HOLD. Start cannot substitute for Resume. |
| **Abort** | Request controlled landing. Confirm ABORT, then verify actual landing and disarming. |

## Read results and recover

Open vehicle message history from Fly View's message indicator. Dismiss any numeric `MAV_CMD` rejection popup, then read the complete `LIDRON_CHECK:` result or `LIDRON_START:` failure reason in the history. Mission updates use `LIDRON_STATE:<STATE>`. An accepted command means the request was accepted, not that flight completed; confirm the resulting state. A quiet screen alone is not proof of success.

For busy replies, wait for the pending command to finish. For denied requests, fix the stated failure or use the action appropriate to the current state, then retry once. For unsupported commands, verify the file and bridge versions. For service or connection failures, restore the services/link and recheck state. Abort remains the action for ending an active mission.

**Start timeout means outcome not confirmed:** the mission may already have started. Read fresh state updates; do not repeatedly press Start. If aborting, send Abort and independently confirm its outcome. Missing or stale status, or an Abort error/timeout, establishes neither cancellation nor a safe landing.

**Do not use Fly View Go to location:** it ends the autonomous mission. **Do not use QGC's Start Mission slider:** it starts PX4 Mission mode without autonomous obstacle avoidance. QGC's native Pause/Hold changes flight mode and triggers PILOT_OVERRIDE; use **Pause in the Actions menu** for a resumable hold.
