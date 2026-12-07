# QGroundControl autonomous mission controls

Use stock **QGC 5.1.5** with the compatible #139 bridge and #141 destination importer. Rehearse in PX4 SITL first. The Sensor-Control-Data-Gathering bridge on main includes #141; on 2026-12-04 the whole workflow (upload plan, Start, landing at the last waypoint) passed in SITL through the bridge.

## Fly from the drone's Wi-Fi

No terminal is needed. Everything on the Pi starts by itself at boot (the containers restart unless stopped).

1. Plug in the battery and wait about two minutes. Away from the lab Wi-Fi the Pi broadcasts the **LiDRON** network (Pi at 10.42.0.1).
2. Join **LiDRON** from the laptop and open QGC. It connects on its own: the Pi's MAVLink router sends the Pixhawk's heartbeat to the network until QGC answers (UDP 14550, QGC's default AutoConnect).
3. The camera video starts as soon as QGC is connected, sent to that laptop. Once in QGC: Application Settings > General > Video, Source **UDP h.264 Video Stream**, port **5600**.
4. Upload the destination plan and use the actions below.

**On the university Wi-Fi** the hotspot never comes up and the broadcast doesn't reach the laptop (different subnets). Add one UDP link in QGC's Comm Links once: server `100.115.167.23` (the Pi's Tailscale IP) port 14550, Automatically Connect on Start. This works on any network with internet, and the Pi can still pull from GitHub.

**SiK radio + video.** Plug in the ground radio as usual; QGC connects over it. Telemetry, the Actions menu and the `LIDRON_*` replies all work over the radio, because PX4 forwards between the radio port (TELEM1) and the Pi's USB. The video can't fit in 57600 baud, so the laptop also needs a Wi-Fi link to the Pi (the hotspot or the Tailscale link above). QGC then shows one vehicle with two links, and the video starts as soon as the Wi-Fi link is up. Without Wi-Fi you still fly over the radio, just without video.

The router owns the Pixhawk's USB port. Stop it (`docker stop mavlink-router`) before tools that open the port themselves, like `getlog.py` or `pxset.py`, and start it after.

## Load the controls

1. In Application Settings, set the application load/save path to a folder on the T9 drive, such as `E:\LiDRON\QGroundControl`. Copy `integration/qgc/LiDRON-Actions.json` into its `MavlinkActions` subfolder.
2. Open Application Settings > Fly View > MAVLink Actions. Select `LiDRON-Actions.json` under **Fly View Actions**. Reopen settings or restart QGC if the file is absent.
3. Connect to the simulated vehicle. In Fly View > Actions, find **Check, Start, Pause, Resume, Abort**. Select by full label; menu positions change in flight. In Analyze Tools > MAVLink Inspector, verify bridge component **192**, a heartbeat at about 1 Hz, and fresh `LIDRON_STATE:` messages. If absent, restore the bridge connection before proceeding.

## Upload the destination

Open **Plan View**, create a plan with ordinary waypoints, and place the **last waypoint** at the intended destination. Press **Upload** and wait for successful completion. Saving a plan locally does not upload it. If you change the destination, upload again before Start. With #141, Start rereads the uploaded plan and selects its last waypoint. The Takeoff item's altitude sets the cruise height for that flight (2 to 15 m above the pad, otherwise Start refuses). Without a Takeoff item it flies at the configured `cruise_altitude_m`. Waypoint altitudes are ignored. Uploading alone does not start flight.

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
