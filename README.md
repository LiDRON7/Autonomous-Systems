# LiDRON Autonomous Systems

This code flies the drone on its own. It maps obstacles with the OAK-D camera, plans a path with A*, sends the flight commands to PX4 and checks the landing spot with the LiDAR. The same container runs in simulation and on the drone's Raspberry Pi 5 (ROS 2 Jazzy, PX4 v1.15).

1. [Fly it in the field](#1-fly-it-in-the-field)
2. [Test it in simulation](#2-test-it-in-simulation)
3. [How it works](#3-how-it-works)

## 1. Fly it in the field

You run the whole flight from QGroundControl 5.1.5. Where it goes, how high it flies, and when it starts all come from there.

<img src="docs/img/qgc-steps.svg" alt="Three steps in QGC: in Plan view set the Takeoff altitude and the last waypoint and press Upload, then press Start in the Actions menu, then use Pause, Resume, Abort or RTL while it flies">

<img src="docs/img/flight-profile.svg" alt="Side view of a flight: climb from the pad to the cruise height, fly to the last waypoint around obstacles, land. A dashed line shows RTL flying home at RTL_RETURN_ALT">

| You want to set | Where in QGC |
| --- | --- |
| Where it lands | The last waypoint of the plan. It ignores the waypoints before it and every waypoint's altitude. |
| Cruise height | The altitude of the plan's Takeoff item, 2 to 15 m above the pad. Outside that, Start refuses and QGC shows why. With no Takeoff item it flies at `cruise_altitude_m` from the yaml (5 m). The height only counts for that one flight. |
| Return home height | Only used when you press RTL, and then PX4 flies the drone home, not the autonomy. Set `RTL_RETURN_ALT` (the height it flies home at) and `RTL_DESCEND_ALT` (the height it comes down to over the pad) in Vehicle Configuration > Parameters. |

Don't use Fly View's Go to location, because it ends the autonomous mission. Don't use the Start Mission slider either: it flies PX4's own mission with no obstacle avoidance. The Pause button in QGC's toolbar hands the drone back to the pilot, so for a pause you can resume, use Pause in the Actions menu.

### The day before

Do this once, on the lab Wi-Fi. After that you don't run anything in the field: every container has `restart: unless-stopped`, so they all come up by themselves when you plug in the battery, and the autonomy only rebuilds when its code changed.

```bash
ssh lidron-cranberry@lidron-cranberry
cd ~/LiDRON/Autonomous-Systems && git fetch && git checkout Release-1.0 && git pull
docker compose -f integration/compose.hardware.yml up -d --build
cd ~/LiDRON/Sensor-Control-Data-Gathering && git fetch && git checkout Release-1.0 && git pull
docker compose up -d --build px4-agent oak-d mavlink-router qgc-command-bridge   # Huntsman: add velodyne
```

Both repos must be on the same release. The autonomy and the QGC bridge share the `SetGpsDestination` service, and two different builds of it can't talk to each other.

Then check it, and wait until the autonomy has finished building (a few minutes when its code changed):

```bash
docker ps --format '{{.Names}}  {{.Status}}'   # lidron_autonomy, qgc-command-bridge, mavlink-router, px4-agent, oak-d all "Up"
docker logs --tail 5 lidron_autonomy           # ends with the nodes running, not colcon
sudo reboot                                    # optional: proves it all comes back by itself
```

If you stopped a container on purpose (like `docker stop mavlink-router` for `getlog.py`), it stays stopped after a reboot too. Start it again with `docker start mavlink-router` before you pack up.

On a new Pi, follow [Pi setup](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/pi-setup.md) first, and tell it which drone it is, once: `echo DRONE=widow > integration/.env` (or `DRONE=huntsman`). The autonomy refuses to start without it. It loads `src/bringup/config/hardware.yaml`, then that drone's own numbers (`widow.yaml` or `huntsman.yaml`: camera position, LiDAR mount), and waits. Nothing flies until you press Start. The very first build takes about an hour because it compiles the PX4 messages.

`hardware.yaml` sets `require_lidar: false`, so the drone lands at the destination without checking the ground. Widow has no LiDAR, so it stays that way. For Huntsman, change it to `true` once the LiDAR is mounted and its cloud looks right in RViz.

### Step 1: connect

The SiK radio is the main link. Everything goes over it (the map, the plan upload, the Actions and their replies) except the camera video, which needs Wi-Fi. The radio reaches much further than the Pi's Wi-Fi, so out of Wi-Fi range you only lose the video.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/qgc-links-dark.png">
  <img alt="QGC on the laptop reaches the Pixhawk over the SiK radio, the Pixhawk passes it to the Pi over USB, the Pi sends video back over the LiDRON Wi-Fi, and the pilot's RC transmitter has its own link to the Pixhawk" src="docs/architecture/qgc-links-light.png">
</picture>

1. Put the drone on the takeoff spot and plug in the battery. Wait about two minutes while the Pi starts the autonomy, the bridge and the MAVLink router.
2. Plug the ground SiK radio into the laptop's USB.
3. Open QGC. It finds the radio by itself (57600 baud), and the drone shows up on the map with its GPS position.
4. For video, also join the Wi-Fi network **LiDRON** on the laptop. QGC then shows the same drone on two links, and the video starts by itself. The first time, set Application Settings > General > Video to Source **UDP h.264 Video Stream**, port **5600**.

The first time on a laptop, also load the Actions file as the [operator guide](docs/qgc-operator-guide.md#load-the-controls) explains.

### Step 2: make the plan

1. Click the QGC logo at the top left and pick **Plan**.
2. Click **Takeoff** in the left toolbar. In the Takeoff item on the right, set **Altitude** to the cruise height. Use **5 m** unless you have a reason to change it. It must be from 2 to 15 m, and the altitude mode must stay at QGC's default, relative to launch.
3. Click **Waypoint** in the left toolbar, then click the map where the drone should land. If there are several waypoints, only the last one counts.
4. Click **Upload** at the top and wait until it no longer says the upload is required. Saving the plan to a file doesn't upload it.

### Step 3: set the return height

These only matter if someone presses RTL. Then PX4 flies home by itself, with no obstacle avoidance.

1. Click the QGC logo, then **Vehicle Configuration**, then **Parameters**.
2. Type `RTL_RETURN_ALT` in the search box, click it, enter the height it should fly home at, and click **Save**. It must be higher than anything between the landing spot and the pad.
3. Do the same for `RTL_DESCEND_ALT`, the height it comes down to over the pad before it lands. Keep it at or below `RTL_RETURN_ALT`.

PX4 keeps these values after a reboot, so you only set them again when the field changes.

### Step 4: fly

1. Go back to **Fly** view (QGC logo, then Fly).
2. The pilot holds the RC transmitter, ready to take over.
3. Open **Actions** and press **Start**. Start runs the preflight check, arms and takes off. If the check fails it doesn't fly, and QGC's message list says why (`LIDRON_START:`).
4. Watch the messages (`LIDRON_STATE:`). It climbs, flies to the waypoint, and lands. It is done when it says `COMPLETE` and the motors stop.

While it flies:

| To | Do this |
| --- | --- |
| Hover and wait | Actions > **Pause**, then Actions > **Resume** to carry on |
| Land where it is | Actions > **Abort** |
| Fly it home | Switch the flight mode to **Return** (RTL) |
| Fly it yourself | Flip the flight mode switch on the RC, for example to Position. Moving the sticks alone doesn't take over, because Widow's `COM_RC_OVERRIDE` is 1. The autonomy stops and won't take the drone back. |

### Change things

| To change | Where | Then |
| --- | --- | --- |
| Where it lands | Drag the last waypoint in Plan view | Upload, then Start |
| Cruise height for this flight | The Takeoff item's Altitude in Plan view | Upload, then Start |
| Default cruise height (no Takeoff item) | `cruise_altitude_m` in `src/bringup/config/hardware.yaml` on the Pi | `docker restart lidron_autonomy` |
| Return home height | `RTL_RETURN_ALT` and `RTL_DESCEND_ALT` in Parameters | Save |

You can't change a plan during a flight. Land first, then upload the new one and press Start again.

### After the flight: print a mission timeline

On the ground computer, install the reader dependencies in a Python virtual environment with
`python -m pip install 'mcap>=1.7,<2' 'rosbags>=0.11,<0.12'`. Run from the repository root:

```bash
python scripts/mission_timeline.py /path/to/copied-flight-directory
```

You can also pass the bag directory or an individual MCAP segment. The reader uses the ROS
message definitions embedded in the bag. It prints autonomy status, preflight results, PX4
arming and mode changes, and unsuccessful command acknowledgements. Earlier events have
negative times relative to PX4 arming. If the clock offset is unavailable, the first recorded
armed sample may serve as an approximate origin. A bag without an armed sample is labeled as
elapsed time from its first event. After an interrupted recording, the reader prints the
events from complete readable records and warns about the unreadable tail.

## 2. Test it in simulation

### Start it

Clone [Simulation](https://github.com/LiDRON7/Simulation) next to this repo, then:

```bash
./scripts/simulation.sh up
```

`DRONE=` in `Simulation/.env` picks the drone for both the simulator and the autonomy config. The simulator has no RC transmitter, so `simulation.yaml` sets `require_rc: false` and the preflight check skips the RC link there. On the drone it stays on. `./scripts/simulation.sh down` stops it. Machine setup (Linux, macOS, Windows) is in the Simulation README.

### Fly it from QGC

The same steps as in the field, with the simulator in place of the drone.

1. In `Sensor-Control-Data-Gathering`, start the QGC bridge with `docker compose up -d --build qgc-command-bridge`. Start only the bridge. The router in that file is for the real Pixhawk.
2. Open QGC on the same machine. It connects by itself on UDP 14550.
3. The first time, load the Actions file as the [operator guide](docs/qgc-operator-guide.md#load-the-controls) explains.
4. In Plan view, set the Takeoff altitude and put the last waypoint where you want it to land. Press Upload.
5. In Fly view, open Actions and press Start. Watch it fly in Gazebo. QGC's messages show each state change as `LIDRON_STATE:`.

### Fly it from a terminal

You can also fly without QGC, using ROS commands inside the autonomy container. `scripts/sim_scenarios.sh` flies this way.

```bash
docker exec -it lidron_autonomy bash
source /autonomy/install/setup.bash
```

1. Check input freshness, PX4 readiness, disarmed state, battery, failsafe flags and GPS. Only fly if it says `success: true`.
   `ros2 service call /autonomy/preflight_check std_srvs/srv/Trigger {}`
2. Set where to go, here 8 m north:
   `ros2 service call /autonomy/set_local_destination interfaces/srv/SetLocalDestination '{north: 8.0, east: 0.0, down: -5.0}'`
   The drone flies at `cruise_altitude_m` above where it took off. `down` (negative is up) only counts when it asks for more height than that, so a destination at ground level does not fly the drone into the ground.
3. Start within 30 seconds of a passing check (repeat step 1 if it expired):
   `ros2 service call /autonomy/enable std_srvs/srv/SetBool '{data: true}'`
4. Watch it:
   `ros2 topic echo /autonomy/state`
5. Stop and land if anything looks wrong:
   `ros2 service call /autonomy/abort std_srvs/srv/Trigger {}`

The pilot can take over at any time with the RC transmitter, or switch to Land, Hold or RTL in QGroundControl. Any mode change away from Offboard stops the autonomy, and so does a PX4 failsafe: it sends nothing more until the drone is disarmed and you start a new mission.

### Run every scenario

`./scripts/sim_scenarios.sh` flies every way a mission can end (A to B, around a tree, abort, pause, pilot takeover, a bad landing spot, crashes) and says PASS or FAIL. These come from the runs on my Ubuntu PC (RTX 3060 Ti, real time, camera and LiDAR on). Every scenario and its result is in the [Simulation README](https://github.com/LiDRON7/Simulation#test-every-way-a-mission-can-end).

| | |
| --- | --- |
| <img src="docs/img/114-takeover-path.png" width="420" alt="Flight path when the pilot takes over mid-mission"> | The pilot switches PX4 to Hold mid-mission. The autonomy stands down and doesn't take the drone back (#114). |
| <img src="docs/img/119-cruise-after.png" width="420" alt="Height over a mission with a ground-level destination"> | A destination at ground level: it still cruises 5 m above the pad and only comes down at the goal (#119). |
| <img src="docs/img/121-guards-after.png" width="420" alt="Obstacle map without Huntsman's own prop guards"> | Huntsman's camera sees its own prop guards. With `map.min_range_m` they stay out of the map, so the planner finds its way (#121). |
| <img src="docs/img/crate-after.png" width="420" alt="Huntsman refusing to land on a crate"> | Sent onto a 1 m crate, Huntsman refuses the lid and lands next to it (#124). |
| <img src="docs/img/avoid-rate.png" width="420" alt="How close each drone came to the tree over every run"> | How close each drone came to the tree over every avoid run (#126). |

### Check a mission timeline

Start recording before preflight inside `lidron_autonomy`:

```bash
ros2 bag record -s mcap -o /tmp/issue145-flight /autonomy/status /autonomy/preflight_result /fmu/out/vehicle_status /fmu/out/vehicle_command_ack /fmu/out/timesync_status
```

Use the obstacle route in `scripts/sim_scenarios.sh` (the `avoid` scenario). While the
mission is active, pause and resume with `/autonomy/enable` set to `false` then `true`,
then call `/autonomy/abort`. Record through PX4 disarming. Verify that the hold reason,
resume, abort, and PX4 mode changes appear in time order. Use a separate interrupted
recording to check recovery. Print it as in [After the flight](#after-the-flight-print-a-mission-timeline). Run the automated tests with
`python -m pytest scripts/test_mission_timeline.py`.

## 3. How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/data-flow-dark.png">
  <img alt="How data moves from the sensors to PX4" src="docs/architecture/data-flow-light.png">
</picture>

It only starts after a preflight check that passed in the last 30 seconds: every input fresh, PX4's own checks passed, disarmed, battery fine, no failsafe flags, and a GPS 3D fix with at least 8 satellites. Then it climbs to the cruise height above the pad (5 m unless the plan's Takeoff altitude says otherwise) and flies toward the goal on an A* path through the camera's obstacle map, replanning when something shows up. At the goal Huntsman checks the ground with the LiDAR (flat, smooth, nothing sticking up, no drop-off like a crate edge). If the spot is unsafe it tries up to 8 nearby spots, and if none is safe it lands where it is. If any input goes stale it hovers, and after the hold timeout it lands.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/algorithm-logic-dark.png">
  <img alt="Mission decision loop and landing check" src="docs/architecture/algorithm-logic-light.png">
</picture>

## More

- [Connect to the Pi](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/connect-to-pi.md): how to SSH into the drone's Pi, at the university or in the field.
- [Pi setup](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/pi-setup.md): wire the drone's Pi, start the containers and check everything works.
- [Pi known issues](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/pi-known-issues.md): every problem we hit on the Pi, why, and the fix.
- [QGC operator guide](docs/qgc-operator-guide.md): every QGC action and what to do when one fails.
- [docs/topics.md](docs/topics.md): every topic and service, who sends it and who uses it.
- [docs/reference.md](docs/reference.md): parameters, tests and troubleshooting.
- `docs/architecture/`: the diagrams. Open the `.excalidraw` files at [excalidraw.com](https://excalidraw.com) to edit them.
