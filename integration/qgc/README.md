# QGroundControl autonomy actions

Load [LiDRON-Actions.json](LiDRON-Actions.json) in stock QGroundControl 5.1.5. Follow the [operator guide](../../docs/qgc-operator-guide.md) or its [one-page PDF](../../docs/qgc-operator-guide.pdf).

## Command contract

Each action sends one COMMAND_LONG to component **192** of QGC's active vehicle. All seven parameters are explicitly zero. The system ID is selected by QGC from the active vehicle; it is not hardcoded in this file. If the bridge uses a different component ID, update every `compId` and validate routing before use.

| Action label | MAVLink command | ID |
| --- | --- | --- |
| Check | MAV_CMD_USER_1 | 31010 |
| Start | MAV_CMD_USER_2 | 31011 |
| Pause | MAV_CMD_USER_3 | 31012 |
| Resume | MAV_CMD_USER_4 | 31013 |
| Abort | MAV_CMD_USER_5 | 31014 |

These mappings come from the [#139 contract at 9e54692](https://github.com/LiDRON7/Sensor-Control-Data-Gathering/blob/9e54692066f5c47e937c2fe21133ae2d592335ba/docs/topics.md). Start delegates the complete authorization and correlated preflight sequence to the bridge. The action file performs no ROS calls, state inference, command sequencing, or flight-control logic.

## Separate Pause and Resume

#140 describes four controls, including Pause/Resume. This local implementation uses **five actions**, with separate Pause and Resume, as approved for this work. QGC's [5.1.5 action loader](https://github.com/mavlink/qgroundcontrol/blob/v5.1.5/src/QmlControls/MavlinkActionManager.cc) reads a fixed command per action; its [sender](https://github.com/mavlink/qgroundcontrol/blob/v5.1.5/src/QmlControls/MavlinkAction.cc) sends that command directly. Neither supports a state-dependent toggle in JSON. The #139 bridge exposes separate commands for these operations. No QGC fork or bridge changes are needed for five actions.

The custom actions are labeled Check, Start, Pause, Resume, and Abort. Use Pause in the Actions menu for the autonomy hold; QGC's native Pause/Hold toolbar control changes flight mode and triggers pilot override.

## Supported QGC format

This file targets the version 1 **MavlinkActions** format used by QGC 5.1.5, including required descriptions. QGC 4.4's older **CustomActions** format and installation settings differ; this file is not supplied as a validated 4.4 configuration. See the official [action documentation](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/custom_actions/custom_actions.html) and [Fly View settings](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/fly_view.html).

QGC 5.1.5 lists JSON files from the application save path's `MavlinkActions` folder in Application Settings > Fly View > MAVLink Actions > Fly View Actions. The [settings implementation](https://github.com/mavlink/qgroundcontrol/blob/v5.1.5/src/AppSettings/MavlinkActionSettings.qml) displays the actual folder. Keep QGC's LiDRON save path, telemetry, and evidence on the T9 drive.

## Replies and dependencies

The bridge returns COMMAND_ACK and STATUSTEXT; it reports mission state independently. Accepted is result 0, busy is 1, denied is 2, unsupported is 3, and failed is 4. QGC may display a numeric command name for these user commands. Use `LIDRON_CHECK:`, `LIDRON_START:`, and `LIDRON_STATE:` messages to interpret the result. ACK acceptance alone is not mission completion. Start and Abort timeouts require checking actual mission state and vehicle outcome.

Use autonomy containing #146 and a compatible #139 bridge. The inspected bridge branch lacks the #141 mission importer. The operator guide documents the intended Plan View workflow with an explicit dependency gate; it does not claim that uploading a plan currently sets the autonomy goal. Full issue acceptance requires #141 and the integrated SITL checks.
