"""
epuck_waypoint_nav.py  — Two-Path Navigation + Obstacle Avoidance
==================================================================

Layout:
  GREEN (0.60,-0.75) = start  (bottom-right)
  RED   (0.60, 0.75) = end    (top-right)

  PATH 1 — CYAN  markers, right side, SHORT (~1.50 m)  ← robot selects this
    GREEN -> P1_W1(0.65,-0.20) -> P1_W2(0.65,0.30) -> RED

  PATH 2 — ORANGE markers, left arc,  LONG  (~3.00 m)
    GREEN -> P2_W1 -> P2_W2 -> P2_W3 -> P2_W4 -> P2_W5 -> RED

Two solid obstacles are placed on Path 1. The robot:
  1. Selects the shorter path (Path 1 / CYAN) at startup.
  2. Navigates waypoint-to-waypoint using GPS + encoder fusion.
  3. Reads all 8 IR proximity sensors every step.
  4. When an obstacle is detected:
       - Enters AVOID mode: decides which side is clearer and arcs that way.
       - Holds the escape arc for AVOID_MIN_STEPS before checking clearance.
       - Hard-spin fallback after AVOID_SPIN_STEPS if still blocked.
  5. After clearing, re-enters NAV toward the NEXT un-reached waypoint.
  6. Stops completely at RED.

FIX SUMMARY vs original:
  - IR_THRESHOLD raised 80 -> 120  (cleaner trigger, less jitter)
  - IR_CLEAR_THRESHOLD raised 60 -> 80  (don't exit avoidance too early)
  - AVOID_MIN_STEPS raised 25 -> 60  (enough steps to fully clear box side)
  - AVOID_SPEED raised 3.0 -> 3.5
  - Avoidance steering: replaced weighted-sum (could cancel to ~0) with a
    decisive left/right arc based on which side has the LOWER sensor reading.
  - Hard-spin fallback after 2x min steps if robot is still stuck.
  - Goal resumption uses gidx (next un-reached) not nearest_remaining
    (which could re-pull robot back toward the obstacle it just passed).

IR sensor layout on e-puck (indices 0-7, clockwise from front-right):
   ps0 = front-right    ps7 = front-left
   ps1 = right-front    ps6 = left-front
   ps2 = right          ps5 = left
   ps3 = rear-right     ps4 = rear-left
"""

from controller import Robot
import math

# ── Waypoint coordinates ──────────────────────────────────────────────────────
WP_COORDS = {
    "GREEN":  ( 0.60, -0.75),
    "RED":    ( 0.60,  0.75),
    "P1_W1":  ( 0.65, -0.20),
    "P1_W2":  ( 0.65,  0.30),
    "P2_W1":  ( 0.10, -0.65),
    "P2_W2":  (-0.35, -0.40),
    "P2_W3":  (-0.55,  0.05),
    "P2_W4":  (-0.35,  0.50),
    "P2_W5":  ( 0.10,  0.70),
}

PATH_1 = ["GREEN", "P1_W1", "P1_W2", "RED"]
PATH_2 = ["GREEN", "P2_W1", "P2_W2", "P2_W3", "P2_W4", "P2_W5", "RED"]

# ── E-puck constants ──────────────────────────────────────────────────────────
WHEEL_RADIUS = 0.0205
AXLE_LENGTH  = 0.052
MAX_SPEED    = 6.28

ARRIVED_DIST  = 0.08
KP_TURN       = 5.0
CRUISE_SPEED  = 4.5
TURN_SPEED    = 1.5
SLOW_RADIUS   = 0.18
SLOW_SPEED    = 2.5

# ── Obstacle avoidance — tuned ────────────────────────────────────────────────
IR_THRESHOLD       = 120.0   # raised from 80
IR_CLEAR_THRESHOLD = 80.0    # raised from 60
AVOID_SPEED        = 3.5     # raised from 3.0
AVOID_TURN_GAIN    = 5.0
AVOID_MIN_STEPS    = 60      # raised from 25
AVOID_SPIN_STEPS   = 120     # hard-spin fallback threshold

# ── Helpers ───────────────────────────────────────────────────────────────────
def seg_len(a, b):
    ax, ay = WP_COORDS[a]; bx, by = WP_COORDS[b]
    return math.hypot(bx - ax, by - ay)

def path_length(path):
    return sum(seg_len(path[i], path[i+1]) for i in range(len(path)-1))

def wrap_angle(a):
    while a >  math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# ── Path selection ────────────────────────────────────────────────────────────
def select_path():
    len_1 = path_length(PATH_1)
    len_2 = path_length(PATH_2)

    print("\n" + "="*62)
    print("  PATH COMPARISON   GREEN -> RED")
    print("="*62)
    print(f"  Path 1 (CYAN  / right, SHORT):  {len_1:.3f} m")
    for i in range(len(PATH_1)-1):
        print(f"    {PATH_1[i]:7s} -> {PATH_1[i+1]:7s}  "
              f"{seg_len(PATH_1[i], PATH_1[i+1]):.3f} m")
    print(f"  Path 2 (ORANGE/ left arc, LONG): {len_2:.3f} m")
    for i in range(len(PATH_2)-1):
        print(f"    {PATH_2[i]:7s} -> {PATH_2[i+1]:7s}  "
              f"{seg_len(PATH_2[i], PATH_2[i+1]):.3f} m")
    print("-"*62)
    if len_1 <= len_2:
        chosen, label, saving = PATH_1, "1  [CYAN - right, SHORT]", len_2 - len_1
    else:
        chosen, label, saving = PATH_2, "2  [ORANGE - left, SHORT]", len_1 - len_2
    print(f"  >> SELECTED Path {label}  (saves {saving:.3f} m)")
    print("="*62 + "\n")
    return chosen, label

# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    robot    = Robot()
    timestep = int(robot.getBasicTimeStep())

    chosen_path, path_label = select_path()
    goals = [(name, WP_COORDS[name]) for name in chosen_path[1:]]

    lm = robot.getDevice("left wheel motor")
    rm = robot.getDevice("right wheel motor")
    lm.setPosition(float("inf")); rm.setPosition(float("inf"))
    lm.setVelocity(0.0);          rm.setVelocity(0.0)

    lps = robot.getDevice("left wheel sensor")
    rps = robot.getDevice("right wheel sensor")
    lps.enable(timestep); rps.enable(timestep)

    gps = robot.getDevice("gps")
    if gps:
        gps.enable(timestep)
        print("[OK]  GPS enabled")
    else:
        print("[WARN] GPS not found - odometry only")

    # ── First-Person View (FPV) camera ────────────────────────────────────────
    camera = robot.getDevice("camera")
    if camera:
        camera.enable(timestep)
        cam_w = camera.getWidth()
        cam_h = camera.getHeight()
        print(f"[OK]  FPV camera enabled  ({cam_w}x{cam_h})")
    else:
        cam_w = cam_h = 0
        camera = None
        print("[WARN] Camera not found - FPV disabled")

    display = robot.getDevice("camera_display")
    if display and camera:
        print("[OK]  FPV display ready - first-person view active")
    else:
        display = None
        print("[WARN] FPV display not available")

    ps = []
    for i in range(8):
        sensor = robot.getDevice(f"ps{i}")
        sensor.enable(timestep)
        ps.append(sensor)
    print("[OK]  8 IR proximity sensors enabled")

    robot.step(timestep)
    prev_l = lps.getValue()
    prev_r = rps.getValue()

    if gps:
        gv = gps.getValues(); rx, ry = gv[0], gv[1]
    else:
        rx, ry = WP_COORDS["GREEN"]

    theta = math.pi / 2
    prev_gps_x, prev_gps_y = rx, ry

    mode        = "NAV"
    avoid_steps = 0
    avoid_dir   = 1.0   # +1 = turn left, -1 = turn right
    gidx        = 0

    gname, (tx, ty) = goals[gidx]
    print(f"[NAV] Path {path_label}  |  {len(goals)} goals")
    print(f"[NAV] Goal 1/{len(goals)}: {gname}  ({tx:.2f},{ty:.2f})\n")

    while robot.step(timestep) != -1:

        # ── FPV: copy camera image to the on-robot Display ───────────────────
        if camera and display:
            img = camera.getImage()
            if img:
                ir = display.imageNew(img, display.BGRA, cam_w, cam_h)
                display.imagePaste(ir, 0, 0, blend=False)
                display.imageDelete(ir)

        if gidx >= len(goals):
            lm.setVelocity(0.0); rm.setVelocity(0.0)
            print("\n[DONE] *** Robot stopped at RED marker - mission complete! ***")
            break

        # Odometry
        el = lps.getValue(); er = rps.getValue()
        dl = (el - prev_l) * WHEEL_RADIUS
        dr = (er - prev_r) * WHEEL_RADIUS
        prev_l, prev_r = el, er
        d_centre = (dl + dr) / 2.0
        theta    = wrap_angle(theta + (dr - dl) / AXLE_LENGTH)

        # GPS fusion
        if gps:
            gv = gps.getValues(); rx, ry = gv[0], gv[1]
            dx = rx - prev_gps_x; dy = ry - prev_gps_y
            if math.hypot(dx, dy) > 0.004:
                theta = wrap_angle(
                    theta + 0.7 * wrap_angle(math.atan2(dy, dx) - theta))
            prev_gps_x, prev_gps_y = rx, ry
        else:
            rx += d_centre * math.cos(theta)
            ry += d_centre * math.sin(theta)

        # IR sensors
        ir_vals = [s.getValue() for s in ps]
        front_left_val  = max(ir_vals[7], ir_vals[6])
        front_right_val = max(ir_vals[0], ir_vals[1])
        front_max       = max(front_left_val, front_right_val)

        # ── NAV ──────────────────────────────────────────────────────────────
        if mode == "NAV":

            if front_max > IR_THRESHOLD:
                mode        = "AVOID"
                avoid_steps = 0
                # Turn toward the clearer side
                if front_left_val <= front_right_val:
                    avoid_dir = 1.0   # turn left  — obstacle on right
                    side_str  = "LEFT  (obstacle on right)"
                else:
                    avoid_dir = -1.0  # turn right — obstacle on left
                    side_str  = "RIGHT (obstacle on left)"
                print(f"[AVOID] Obstacle! IR={front_max:.0f}  "
                      f"L={front_left_val:.0f} R={front_right_val:.0f}  "
                      f"-> turning {side_str}  pos=({rx:.3f},{ry:.3f})")

            else:
                gname, (tx, ty) = goals[gidx]
                dist = math.hypot(tx - rx, ty - ry)

                if dist < ARRIVED_DIST:
                    print(f"[OK]  Reached {gname}  pos=({rx:.3f},{ry:.3f})  err={dist:.3f} m")
                    gidx += 1
                    if gidx < len(goals):
                        nn, (nx, ny) = goals[gidx]
                        print(f"[NAV] Goal {gidx+1}/{len(goals)}: {nn}  ({nx:.2f},{ny:.2f})")
                    continue

                heading_err = wrap_angle(math.atan2(ty - ry, tx - rx) - theta)
                abs_err     = abs(heading_err)
                approach    = clamp(dist / SLOW_RADIUS, 0.0, 1.0)

                if abs_err > math.radians(60):
                    fwd  = TURN_SPEED * 0.2
                    turn = math.copysign(MAX_SPEED * 0.85, heading_err)
                elif abs_err > math.radians(25):
                    fwd  = TURN_SPEED
                    turn = KP_TURN * heading_err
                else:
                    fwd  = SLOW_SPEED + (CRUISE_SPEED - SLOW_SPEED) * approach
                    turn = KP_TURN * heading_err

                lm.setVelocity(clamp(fwd - turn, -MAX_SPEED, MAX_SPEED))
                rm.setVelocity(clamp(fwd + turn, -MAX_SPEED, MAX_SPEED))

        # ── AVOID ─────────────────────────────────────────────────────────────
        else:
            avoid_steps += 1

            if avoid_steps > AVOID_SPIN_STEPS:
                # Hard in-place spin to escape corner traps
                spin = MAX_SPEED * 0.7 * avoid_dir
                lm.setVelocity(-spin)
                rm.setVelocity( spin)
            else:
                # Decisive arc away from obstacle
                if avoid_dir > 0:   # turn left
                    lm.setVelocity(clamp(AVOID_SPEED - AVOID_TURN_GAIN, -MAX_SPEED, MAX_SPEED))
                    rm.setVelocity(clamp(AVOID_SPEED + AVOID_TURN_GAIN, -MAX_SPEED, MAX_SPEED))
                else:               # turn right
                    lm.setVelocity(clamp(AVOID_SPEED + AVOID_TURN_GAIN, -MAX_SPEED, MAX_SPEED))
                    rm.setVelocity(clamp(AVOID_SPEED - AVOID_TURN_GAIN, -MAX_SPEED, MAX_SPEED))

            # Resume only after min steps AND front is fully clear
            if avoid_steps >= AVOID_MIN_STEPS and front_max < IR_CLEAR_THRESHOLD:
                gname, (tx, ty) = goals[gidx]
                print(f"[CLEAR] Obstacle cleared after {avoid_steps} steps. "
                      f"Resuming -> {gname} ({tx:.2f},{ty:.2f})  pos=({rx:.3f},{ry:.3f})")
                mode = "NAV"


if __name__ == "__main__":
    main()
