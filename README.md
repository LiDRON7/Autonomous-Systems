# LiDRON Autonomous Systems

This code flies the drone on its own. It maps obstacles with the OAK-D camera, plans a path around them with A*, sends the flight commands to PX4 and checks the landing spot with the LiDAR. The same container runs in the simulator and on the drone's Raspberry Pi 5 (ROS 2 Jazzy, PX4 v1.15).

<img src="docs/img/flight-profile.svg" alt="Side view of a flight: climb from the pad to the cruise height, fly to the last waypoint around obstacles, land. A dashed line shows RTL flying home at RTL_RETURN_ALT">

## Fly it

You fly the whole mission from QGroundControl.

<img src="docs/img/qgc-steps.svg" alt="Three steps in QGC: in Plan view set the Takeoff altitude and the last waypoint and press Upload, then press Start in the Actions menu, then use Pause, Resume, Abort or RTL while it flies">

1. Plug in the battery. The Pi starts everything by itself in about two minutes.
2. Plug the ground SiK radio into the laptop and open QGC. For video, also join the **LiDRON** Wi-Fi.
3. In Plan view, set the Takeoff altitude (the cruise height, 2 to 15 m) and put the last waypoint where it should land. Press Upload.
4. In Fly view, open Actions and press Start. It climbs, flies around obstacles and lands.

While it flies, Actions has Pause, Resume and Abort. The pilot can take over at any time with the flight mode switch on the RC.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/qgc-links-dark.png">
  <img alt="QGC on the laptop reaches the Pixhawk over the SiK radio, the Pixhawk passes it to the Pi over USB, the Pi sends video back over the LiDRON Wi-Fi, and the pilot's RC transmitter has its own link to the Pixhawk" src="docs/architecture/qgc-links-light.png">
</picture>

The setup the day before, every QGC click, the return home height and what to do after the flight are in [docs/flying.md](docs/flying.md).

## Try it in the simulator

Clone [Simulation](https://github.com/LiDRON7/Simulation) next to this repo, then:

```bash
./scripts/simulation.sh up       # simulator + autonomy
./scripts/sim_scenarios.sh       # every way a mission can end, PASS or FAIL
./scripts/simulation.sh down
```

QGC on the same machine connects by itself, so you can fly the simulator the same way you fly the drone.

| | |
| --- | --- |
| <img src="docs/img/crate-after.png" width="420" alt="Huntsman refusing to land on a crate"> | Sent onto a 1 m crate, Huntsman refuses the lid and lands next to it. |
| <img src="docs/img/avoid-rate.png" width="420" alt="How close each drone came to the tree over every run"> | How close each drone came to the tree over every avoid run. |

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/algorithm-logic-dark.png">
  <img alt="Mission decision loop and landing check" src="docs/architecture/algorithm-logic-light.png">
</picture>

Start only works after a preflight check: every input fresh, PX4's own checks passed, battery fine, and a GPS 3D fix. Then it climbs to the cruise height, flies an A* path through the camera's obstacle map and replans when something shows up. At the goal Huntsman checks the ground with the LiDAR and moves to a nearby spot if it isn't safe. If an input goes quiet it hovers, then lands.

## More

- [docs/flying.md](docs/flying.md): the full field and simulator steps
- [QGC operator guide](docs/qgc-operator-guide.md): every QGC action and what to do when one fails
- [docs/topics.md](docs/topics.md): every topic and service
- [docs/reference.md](docs/reference.md): parameters, tests and troubleshooting
- [Pi setup](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/pi-setup.md) and [connect to the Pi](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/main/docs/connect-to-pi.md)
- `docs/architecture/`: the diagrams, editable at [excalidraw.com](https://excalidraw.com)
