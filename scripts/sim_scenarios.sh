#!/usr/bin/env bash
# Fly the autonomy through the simulator's test field and check every way a mission can end.
#
#   ./scripts/simulation.sh up          (another terminal; wait until /autonomy/state is published)
#   ./scripts/sim_scenarios.sh          (all of them, in order, about 45 minutes without a GPU)
#   ./scripts/sim_scenarios.sh abort    (just one)
#
# Positions are Gazebo's own (ground truth), east/north/up in metres. Mission destinations are PX4 local
# north/east from where the drone spawned. The world is Simulation/worlds/outdoor_field.sdf.
set -uo pipefail

autonomy_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
sim_root="${SIMULATION_ROOT:-$autonomy_root/../Simulation}"
drone="${DRONE:-$(grep -s '^DRONE=' "$sim_root/.env" | cut -d= -f2)}"
drone="${drone:-huntsman}"
# Half the motor-to-motor width plus a prop, so clearance is measured from the drone's edge.
case "$drone" in huntsman) radius=0.45 ;; *) radius=0.40 ;; esac

ros() { docker exec lidron_autonomy bash -c "source /autonomy/install/setup.bash && $*" 2>&1; }
# The mission logs every state change; reading the log is far cheaper than starting ros2 for each poll.
state() { docker logs lidron_autonomy 2>&1 | grep -oE "mission_node-[0-9]+\]: process started|Mission [A-Z_]+ -> [A-Z_]+" \
  | tail -1 | awk '/process started/{print "IDLE"; next} {print $NF}'; }
call() { ros "timeout 20 ros2 service call $*" | grep -E "success|accepted|message" | tr -s ' ' | tr '\n' ' '; echo; }
destination() { echo "  destination: N $1 E $2"; call /autonomy/set_local_destination interfaces/srv/SetLocalDestination "'{north: $1, east: $2, down: 0.0}'"; }
enable() { call /autonomy/enable std_srvs/srv/SetBool "'{data: $1}'"; }
px4() { docker exec -w /px4/build/px4_sitl_default drone_px4 timeout 10 ./bin/px4-"$1" "${@:2}" 2>&1; }
nav_state() { px4 listener vehicle_status -n 1 | awk '$1=="nav_state:"{print $2; exit}'; }
armed() { px4 listener vehicle_status -n 1 | grep -q "arming_state: 2"; }
# Gazebo pose: east north up roll pitch yaw
pose() { docker exec drone_sim_dev timeout 10 gz model -m "${drone}_0" -p 2>/dev/null | tr -d '[]' \
  | awk '/XYZ/{getline x; getline r} END{print x, r}'; }
calc() { awk "BEGIN{$1}" </dev/null; }
# All limits are simulator seconds (PX4 runs in lockstep), so a slow machine just takes longer.
sim_now() { px4 listener vehicle_status -n 1 | awk '$1=="timestamp:"{printf "%d", $2/1e6; exit}'; }
sim_sleep() { local end=$(( $(sim_now) + $1 )); while (( $(sim_now) < end )); do sleep 1; done; }

failures=()
fail() { echo "  FAIL: $1"; failures+=("$scenario: $1"); }
ok() { echo "  ok: $1"; }

# Closest the drone's edge came to tree_2 (trunk r 0.12 up to 3.6 m at east 5 north 15, canopy sphere r 1.2 at 4.5 m).
tree_min=99
track() {
  local p="$1"
  # TRACK=file.txt keeps every sample (scenario, sim time, state, pose) for plotting the flight later.
  [ -n "${TRACK:-}" ] && echo "${scenario:-} $(sim_now) ${cur_state:-} $p" >> "$TRACK"
  read -r e n u r pt _ <<<"$p"
  [ -z "${u:-}" ] && return 0
  [ -n "${pt:-}" ] && calc "r=($r); p=($pt); exit !(r*r>1.0 || p*p>1.0)" \
    && { fail "drone flipped (roll $r, pitch $pt)"; return 1; }
  local w we wn wl
  for w in ${walls[@]+"${walls[@]}"}; do
    read -r _ we wn wl <<<"$w"
    wall_min=$(calc "dx=($e)-($we); if(dx<0)dx=-dx; dx-=0.15; if(dx<0)dx=0; dy=($n)-($wn); if(dy<0)dy=-dy; dy-=($wl)/2;
      if(dy<0)dy=0; m=sqrt(dx*dx+dy*dy)-($radius); printf \"%.2f\", (m<($wall_min)?m:($wall_min))")
  done
  calc "exit !(($u)>($up_max))" && up_max=$u
  tree_min=$(calc "dc=sqrt(($e-5)^2+($n-15)^2+($u-4.5)^2)-1.2-($radius);
    dt=sqrt(($e-5)^2+($n-15)^2)-0.12-($radius); if($u>3.6+($radius)) dt=99;
    m=(dc<dt?dc:dt); printf \"%.2f\", (m<($tree_min)?m:($tree_min))")
}

# How many times the mission has gone to REPLANNING so far (a replan can last one 0.1 s tick, too short to poll).
# Simulation/config/depth_relay.py knobs: bad stereo matches, range noise, a ghost patch that follows the camera.
relay() { ros "timeout 20 ros2 param set /depth_relay $1 $2" >/dev/null; }

replans() { docker logs lidron_autonomy 2>&1 | grep -c -- "-> REPLANNING"; }

# Wait until the mission state is $1, for at most $2 seconds. Any further arguments are states that fail it.
wait_state() {
  local want=$1 limit=$2 start; start=$(sim_now); local last="" s p
  while (( $(sim_now) - start < limit )); do
    s="$(state)"; p="$(pose)"
    if [[ "$s" != "$last" ]]; then
      printf '  %-15s %s\n' "$s" "$(awk '{printf "E %5.1f  N %5.1f  up %4.1f", $1, $2, $3}' <<<"$p")"
      last="$s"
    fi
    cur_state="$s"
    track "$p" || return 1
    [[ "$s" == "$want" ]] && return 0
    for bad in "${@:3}"; do [[ "$s" == "$bad" ]] && { fail "went to $s, expected $want"; return 1; }; done
  done
  fail "still $last after ${limit} s, expected $want"
  return 1
}

wait_disarmed() {
  local start; start=$(sim_now)
  while (( $(sim_now) - start < $1 )); do armed || return 0; track "$(pose)" || true; sleep 1; done
  fail "still armed ${1} s later"
  return 1
}

# Where it ended up against where it should be: within $3 m of north $1 east $2 (PX4 local == Gazebo here).
landed_near() {
  local p; p="$(pose)"; read -r e n u _ <<<"$p"
  local d; d=$(calc "printf \"%.2f\", sqrt(($n-($1))^2+($e-($2))^2)")
  if calc "exit !($d<=($3) && ($u)<0.6)"; then ok "on the ground ${d} m from N $1 E $2"
  else fail "ended at E $e N $n up $u, ${d} m from N $1 E $2"; fi
}

# Leave the drone landed, disarmed and the mission idle, whatever the last scenario did.
settle() {
  if armed; then echo "  (landing the leftover flight)"; px4 commander land >/dev/null; wait_disarmed 180 || true; fi
  ros "timeout 20 ros2 param set /mission mission_timeout_s 300.0" >/dev/null
  ros "timeout 20 ros2 param set /mission cruise_altitude_m 5.0" >/dev/null
  relay speckle "${DEPTH_SPECKLE:-0.02}"; relay noise 0.005; relay ghost_m 0.0
  px4 param set SIM_BAT_DRAIN 60 >/dev/null; px4 param set SIM_BAT_MIN_PCT 50 >/dev/null
  px4 param set BAT_LOW_THR 0.15 >/dev/null; px4 param set BAT_CRIT_THR 0.07 >/dev/null; px4 param set BAT_EMERGEN_THR 0.05 >/dev/null
}

# enable needs a passing preflight check from the last 30 s (#110).
fly() {
  tree_min=99; wall_min=99; up_max=0; destination "$1" "$2"
  # Right after start-up PX4's topics can take a few seconds to reach the Pi side: retry for up to a minute.
  local check
  for _ in $(seq 20); do
    check="$(call /autonomy/preflight_check std_srvs/srv/Trigger '{}')"
    [[ "$check" == *"success=True"* ]] && break
    sleep 3
  done
  [[ "$check" == *"success=True"* ]] || echo "  preflight: $check"
  enable true
}

scenario_a_to_b() {
  fly 5.0 5.0
  wait_state COMPLETE 400 ABORT PILOT_OVERRIDE && landed_near 5 5 1.5
}

scenario_avoid() {
  # Straight north from (N 5, E 5) goes through tree_2 at N 15. At the usual 5 m the drone clears the 5.7 m
  # canopy, so cruise at 3 m here: trunk and canopy are both in the way.
  ros "timeout 20 ros2 param set /mission cruise_altitude_m 3.0" >/dev/null
  fly 24.0 5.0
  wait_state COMPLETE 600 ABORT PILOT_OVERRIDE && landed_near 24 5 1.5
  if calc "exit !($tree_min>0.3)"; then ok "closest to the tree: ${tree_min} m"
  else fail "came within ${tree_min} m of the tree (hit it if below 0)"; fi
}

scenario_abort() {
  read -r e0 n0 _ <<<"$(pose)"
  fly 24.0 12.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  sim_sleep 4
  echo "  abort: $(call /autonomy/abort std_srvs/srv/Trigger '{}')"
  wait_state ABORT 10 || return
  [[ "$(nav_state)" == 5 ]] && ok "PX4 is in RTL (nav_state 5)" || fail "PX4 nav_state $(nav_state), expected 5 (RTL)"
  wait_disarmed 240 && landed_near "$n0" "$e0" 3.0
  echo "  a second abort: $(call /autonomy/abort std_srvs/srv/Trigger '{}')"
}

# A destination $2 m west of wherever the drone is: open field, nothing in the way.
west() { read -r e n _ <<<"$(pose)"; dest_n=$(calc "printf \"%.1f\", ($n)"); dest_e=$(calc "printf \"%.1f\", ($e)-($1)"); }

# The camera "seeing" things that are not there, as on the 2026-12-04 and 2026-12-08 flights where an empty field
# boxed the drone in and it turned in place for minutes. Each must still fly, or give up and come home: never spin.
scenario_phantom_speckle() {
  # Five times the usual bad matches and twice the range noise, the whole flight: sun, sky, grass.
  relay speckle 0.10; relay noise 0.01
  fly 5.0 5.0
  wait_state COMPLETE 400 ABORT PILOT_OVERRIDE && landed_near 5 5 1.5
}

scenario_phantom_glare() {
  # Two seconds of a false thing 1.5 m ahead in the middle of the view (sun glare), then clear again.
  fly 24.0 5.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  sim_sleep 3; relay ghost_m 1.5; sim_sleep 2; relay ghost_m 0.0
  wait_state COMPLETE 500 ABORT PILOT_OVERRIDE && landed_near 24 5 1.5
}

scenario_phantom_wall() {
  # A false wall 1.5 m ahead that turns with the camera: indistinguishable from a real one, so it cannot be flown
  # past. The drone must give up within the stuck timeout and return home, not turn in place until the battery dies.
  read -r e0 n0 _ <<<"$(pose)"
  fly 24.0 5.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  relay ghost_m 1.5
  local t0; t0=$(sim_now)
  wait_state ABORT 120 COMPLETE PILOT_OVERRIDE || return
  ok "gave up after $(( $(sim_now) - t0 )) s"
  [[ "$(nav_state)" == 5 ]] && ok "PX4 is in RTL (nav_state 5)" || fail "PX4 nav_state $(nav_state), expected 5 (RTL)"
  relay ghost_m 0.0
  wait_disarmed 240 && landed_near "$n0" "$e0" 3.0
}

scenario_launch_noise() {
  # Four times the range noise during preflight and takeoff: the launch field must not end up on the map.
  relay noise 0.02
  fly 5.0 5.0
  wait_state NAVIGATING 120 ABORT PILOT_OVERRIDE || return  # PLANNING lasts one tick: the first plan has run
  relay noise 0.005
  wait_state COMPLETE 400 ABORT PILOT_OVERRIDE && landed_near 5 5 1.5
}

scenario_hold() {
  west 30; fly "$dest_n" "$dest_e"
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  sim_sleep 1
  echo "  pause: $(enable false)"
  wait_state HOLD 10 || return
  sim_sleep 2; read -r e1 n1 _ <<<"$(pose)"; sim_sleep 10; read -r e2 n2 _ <<<"$(pose)"
  local drift; drift=$(calc "printf \"%.2f\", sqrt(($e2-($e1))^2+($n2-($n1))^2)")
  calc "exit !($drift<1.0)" && ok "held still: moved ${drift} m in 10 s" || fail "moved ${drift} m in 10 s of HOLD"
  echo "  resume: $(enable true)"
  wait_state COMPLETE 400 ABORT PILOT_OVERRIDE && landed_near "$dest_n" "$dest_e" 1.5
}

scenario_takeover() {
  fly 8.0 12.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  sim_sleep 3
  echo "  pilot switches PX4 to Hold"; px4 commander mode auto:loiter >/dev/null
  wait_state PILOT_OVERRIDE 15 || return
  echo "  abort while the pilot flies: $(call /autonomy/abort std_srvs/srv/Trigger '{}')"
  echo "  enable while airborne: $(enable true)"
  sim_sleep 5
  [[ "$(nav_state)" == 4 ]] && ok "PX4 still in Hold, autonomy did not take it back" \
    || fail "PX4 nav_state $(nav_state) after takeover, expected 4 (Hold)"
  [[ "$(state)" == PILOT_OVERRIDE ]] && ok "autonomy still stood down" || fail "autonomy left PILOT_OVERRIDE while armed"
  px4 commander land >/dev/null; wait_disarmed 180
}

scenario_bad_landing() {
  if [[ "$drone" != huntsman ]]; then
    echo "  SKIP: $drone has no LiDAR, so it lands wherever it is sent (see README)"; return
  fi
  # crate_1 (1 m cube) sits at east 10, north 2. The LiDAR check should refuse it and search nearby.
  fly 2.0 10.0
  wait_state COMPLETE 900 PILOT_OVERRIDE || [[ "$(state)" == ABORT ]] || return
  wait_disarmed 180
  read -r e n u _ <<<"$(pose)"
  local d; d=$(calc "printf \"%.2f\", sqrt(($n-2)^2+($e-10)^2)")
  calc "exit !($u<0.6 && ($d)>0.5+($radius)+0.2)" && ok "landed on open ground ${d} m from the crate's centre" \
    || fail "ended at up $u, ${d} m from the crate's centre (on it or touching)"
}

scenario_timeout() {
  local start_e start_n before after
  read -r start_e start_n _ <<<"$(pose)"
  if [[ -z "$start_e" || -z "$start_n" ]]; then
    fail "could not read the takeoff position"
    return
  fi

  before=$(docker logs lidron_autonomy 2>&1 \
    | grep -cF "Mission timeout: returning to takeoff" || true)

  ros "timeout 20 ros2 param set /mission mission_timeout_s 25.0" >/dev/null
  west 50
  fly "$dest_n" "$dest_e"

  if wait_state COMPLETE 120 ABORT PILOT_OVERRIDE; then
    after=$(docker logs lidron_autonomy 2>&1 \
      | grep -cF "Mission timeout: returning to takeoff" || true)
    if (( after <= before )); then
      fail "mission completed without starting a timeout return"
    else
      wait_disarmed 30 && landed_near "$start_n" "$start_e" 1.5
    fi
  fi

  ros "timeout 20 ros2 param set /mission mission_timeout_s 300.0" >/dev/null
}

scenario_battery() {
  echo "  PX4 low battery action (COM_LOW_BAT_ACT): $(px4 param show COM_LOW_BAT_ACT | awk '/COM_LOW_BAT_ACT/{print $NF}')"
  # PX4's load-compensated estimate stays near 17 % in the air, over the default 15 % low threshold, so the failsafe
  # only fired once the motors throttled down for the landing. Raised thresholds and a 20 s drain make it fire mid-cruise
  # on a 40 m flight, which is what this tests: PX4 takes over in the air and autonomy stands down.
  px4 param set SIM_BAT_MIN_PCT 5 >/dev/null; px4 param set SIM_BAT_DRAIN 20 >/dev/null
  px4 param set BAT_LOW_THR 0.5 >/dev/null; px4 param set BAT_CRIT_THR 0.45 >/dev/null; px4 param set BAT_EMERGEN_THR 0.4 >/dev/null
  west 40; fly "$dest_n" "$dest_e"
  wait_state PILOT_OVERRIDE 200 COMPLETE ABORT LANDING || return
  read -r _ _ u _ <<<"$(pose)"
  calc "exit !(($u)>1.0)" && ok "PX4 battery failsafe took over in the air at ${u} m (nav_state $(nav_state))" \
    || fail "PX4 only took over on the ground (${u} m)"
  wait_disarmed 300
  px4 param set SIM_BAT_DRAIN 60 >/dev/null; px4 param set SIM_BAT_MIN_PCT 50 >/dev/null
}

# A wall that shows up 2.5 m ahead mid-flight, with the hardware's 2 m obstacle trigger (#95, #97). Not in the default
# list yet: until #95 is fixed the drone stops in front of it. Run it by name: ./scripts/sim_scenarios.sh popup
# A 0.3 m thick, 6 m tall wall running north-south: wall NAME EAST NORTH LENGTH (Gazebo metres).
walls=()
wall() {
  local name=$1 x=$2 y=$3 len=$4 sdf
  sdf="<sdf version='1.9'><model name='$name'><static>true</static><pose>$x $y 3 0 0 0</pose><link name='l'>"
  sdf+="<collision name='c'><geometry><box><size>0.3 $len 6</size></box></geometry></collision>"
  sdf+="<visual name='v'><geometry><box><size>0.3 $len 6</size></box></geometry></visual></link></model></sdf>"
  docker exec drone_sim_dev gz service -s /world/outdoor_field/create --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 5000 --req "sdf: \"$sdf\"" 2>&1 | grep -q true || return 1
  walls+=("$name $x $y $len")
  echo "  wall $name: centre E $x N $y, $len m long"
}
# Freeze the simulator (PX4 runs in lockstep with it, the autonomy on its clock): simpause true|false.
simpause() { docker exec drone_sim_dev gz service -s /world/outdoor_field/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 5000 --req "pause: $1" >/dev/null 2>&1; }
unwall() {
  local w name
  for w in ${walls[@]+"${walls[@]}"}; do
    read -r name _ <<<"$w"
    docker exec drone_sim_dev gz service -s /world/outdoor_field/remove --reqtype gz.msgs.Entity \
      --reptype gz.msgs.Boolean --timeout 5000 --req "name: \"$name\" type: MODEL" >/dev/null 2>&1
  done
  walls=()
}
# Pass if the drone's edge stayed more than 0.2 m from every wall.
walls_cleared() {
  if calc "exit !($wall_min>0.2)"; then ok "closest to a wall: ${wall_min} m"
  else fail "came within ${wall_min} m of a wall (hit it if below 0)"; fi
}

scenario_popup() {
  west 30; fly "$dest_n" "$dest_e"
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  sim_sleep 4
  # Paused while placing it: creating a model takes about a second, and at 2.2 m/s the wall used to appear 0.8 m
  # ahead instead of 2.5 (seen in a recording), closer than the drone can stop.
  simpause true
  read -r e n _ <<<"$(pose)"
  wall popup "$(calc "printf \"%.2f\", $e-2.5-($radius)")" "$n" 3 || { simpause false; fail "could not place the wall"; return; }
  simpause false
  local replans; replans=$(replans)
  wait_state COMPLETE 500 ABORT PILOT_OVERRIDE && landed_near "$dest_n" "$dest_e" 1.5
  (( $(replans) > replans )) && ok "saw the wall and replanned" || fail "never replanned after the wall appeared"
  walls_cleared
  unwall
}

# Two staggered 3 m walls on the way west, placed before takeoff: around the first on one side, the second on the
# other. The first wall is out of the camera's view by the time the drone passes the second.
scenario_slalom() {
  west 30
  local n0 e0; read -r e0 n0 _ <<<"$(pose)"
  wall slalom_a "$(calc "printf \"%.2f\", $e0-10")" "$(calc "printf \"%.2f\", $n0-1.0")" 3 || { fail "could not place the walls"; return; }
  wall slalom_b "$(calc "printf \"%.2f\", $e0-18")" "$(calc "printf \"%.2f\", $n0+1.0")" 3 || { fail "could not place the walls"; unwall; return; }
  fly "$dest_n" "$dest_e"
  wait_state COMPLETE 600 ABORT PILOT_OVERRIDE && landed_near "$dest_n" "$dest_e" 1.5
  walls_cleared
  unwall
}

# An 8 m wall straight across the way west: a long detour, and from close up its ends are outside the camera's view.
scenario_wide_wall() {
  west 30
  local n0 e0; read -r e0 n0 _ <<<"$(pose)"
  wall wide "$(calc "printf \"%.2f\", $e0-12")" "$n0" 8 || { fail "could not place the wall"; return; }
  fly "$dest_n" "$dest_e"
  wait_state COMPLETE 600 ABORT PILOT_OVERRIDE && landed_near "$dest_n" "$dest_e" 1.5
  walls_cleared
  unwall
}

# What the QGC bridge does (#139, #141): a GPS destination at cruise height, then prepare_start, the preflight
# check for that token and start with it. A wrong token must be refused.
scenario_qgc_start() {
  local ref lat0 lon0 lat lon token reply
  ref="$(ros "timeout 15 ros2 topic echo --once --qos-reliability best_effort /fmu/out/vehicle_local_position" | awk '$1=="ref_lat:"{a=$2} $1=="ref_lon:"{o=$2} END{print a, o}')"
  read -r lat0 lon0 <<<"$ref"
  [[ -n "${lon0:-}" ]] || { fail "no PX4 home reference"; return; }
  west 20
  # Local north/east of the goal to latitude/longitude around PX4's home (same flat-earth model as geo.py).
  lat=$(calc "printf \"%.9f\", $lat0+($dest_n)/6378137*45/atan2(1,1)")
  lon=$(calc "printf \"%.9f\", $lon0+($dest_e)/(6378137*cos($lat0*atan2(1,1)/45))*45/atan2(1,1)")
  tree_min=99; wall_min=99; up_max=0
  echo "  gps destination: $(call /autonomy/set_gps_destination interfaces/srv/SetGpsDestination "'{latitude: $lat, longitude: $lon, altitude: 0.0, use_cruise_altitude: true}'")"
  for _ in $(seq 20); do
    token="$(ros "timeout 20 ros2 service call /autonomy/prepare_start std_srvs/srv/Trigger '{}'" | grep -oE "message='[0-9a-f]{32}'" | cut -d"'" -f2)"
    [[ -n "$token" ]] || { fail "prepare_start gave no token"; return; }
    reply="$(call /autonomy/start_preflight interfaces/srv/StartPreflight "'{authorization_token: $token}'")"
    [[ "$reply" == *"success=True"* ]] && break
    sleep 3
  done
  [[ "$reply" == *"success=True"* ]] || { fail "start preflight: $reply"; return; }
  reply="$(call /autonomy/start interfaces/srv/StartMission "'{authorization_token: 0123456789abcdef0123456789abcdef}'")"
  [[ "$reply" == *"success=False"* ]] && ok "a wrong token is refused" || fail "a wrong token was accepted: $reply"
  # The wrong token does not cancel the real one, but the real one expires 30 s after prepare_start.
  reply="$(call /autonomy/start interfaces/srv/StartMission "'{authorization_token: $token}'")"
  [[ "$reply" == *"success=True"* ]] || { fail "start with the token: $reply"; return; }
  wait_state COMPLETE 500 ABORT PILOT_OVERRIDE && landed_near "$dest_n" "$dest_e" 1.5
  # use_cruise_altitude: 5 m above the pad, whatever the plan's altitude said.
  calc "exit !($up_max>4.0 && $up_max<6.5)" && ok "flew at cruise height (highest ${up_max} m)" || fail "highest point ${up_max} m, expected about 5"
}

scenario_perception_crash() {
  fly 10.0 5.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  echo "  killing perception_node"; ros "pkill -f perception_node" >/dev/null
  # No obstacle flags (both drones) and no landing verdicts (Huntsman) mean HOLD, then a landing after hold_timeout_s (#96).
  wait_state HOLD 15 && wait_state ABORT 60 && ok "held, then landed on its own"
  wait_disarmed 180
  echo "  restarting the autonomy container"; docker restart lidron_autonomy >/dev/null; sleep 30
}

scenario_autonomy_crash() {
  fly 5.0 5.0
  wait_state NAVIGATING 200 ABORT PILOT_OVERRIDE || return
  read -r e n _ <<<"$(pose)"
  echo "  killing mission_node mid-flight"; ros "pkill -f mission_node" >/dev/null
  sim_sleep 6
  local ns; ns="$(nav_state)"
  # COM_OBL_RC_ACT 4 (Land), as on the real Pixhawk (#125).
  [[ "$ns" == 18 ]] && ok "PX4 left Offboard and is landing (nav_state 18)" || fail "PX4 nav_state $ns 6 s after the stream stopped, expected 18 (Land)"
  sim_sleep 10
  read -r e2 n2 u2 _ <<<"$(pose)"
  local d; d=$(calc "printf \"%.2f\", sqrt(($n2-($n))^2+($e2-($e))^2)")
  # PX4 waits COM_OF_LOSS_T (1 s) at up to 2.24 m/s, then brakes (about 1 m) and lands: 3 to 4 m is a normal stop.
  # Before COM_OBL_RC_ACT was set it drifted 15 m.
  calc "exit !($d<5.0)" && ok "stayed within ${d} m of where the autonomy died" || fail "drifted ${d} m after the autonomy died"
  armed && px4 commander land >/dev/null
  wait_disarmed 180
  echo "  restarting the autonomy container"; docker restart lidron_autonomy >/dev/null; sleep 30
}

all=(a_to_b avoid abort hold takeover bad_landing timeout battery popup slalom wide_wall qgc_start perception_crash autonomy_crash
     phantom_speckle phantom_glare phantom_wall launch_noise)
picked=("${@:-${all[@]}}")

echo "drone: $drone. Waiting for PX4 and the autonomy..."
for _ in $(seq 36); do
  px4 commander check | grep -q "Preflight check: OK" && [[ -n "$(state)" ]] && ready=1 && break
  sleep 5
done
[ "${ready:-}" ] || { echo "FAIL: PX4 or /autonomy/state not up. Run ./scripts/simulation.sh up first."; exit 1; }

for scenario in "${picked[@]}"; do
  echo; echo "== $scenario"
  settle
  "scenario_$scenario"
done
settle

echo
if (( ${#failures[@]} )); then printf 'FAILED:\n'; printf '  %s\n' "${failures[@]}"; exit 1; fi
echo "PASS: ${picked[*]}"
