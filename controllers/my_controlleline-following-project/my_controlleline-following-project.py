from controller import Robot
import math

robot = Robot()
timestep = 32

# Motors
leftMotor  = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

# Ground sensors: g[0]=left, g[1]=middle, g[2]=right
g = []
for i in range(3):
    g.append(robot.getDevice('gs' + str(i)))
    g[-1].enable(timestep)

# ---- Line-following tunables ----
MAX_SPEED = 6.28
BASE      = 0.35 * MAX_SPEED   # forward speed. Lower = tracks tight curves better
KP        = 3.0                # steering strength. Raise if it under-turns
THRESH    = 500                # sensor value BELOW this = on the black line
SEARCH    = 0.35 * MAX_SPEED   # pivot speed while re-finding a lost line

# ---- Finish detection ----
ENABLE_FINISH = True        
FINISH_FRAMES = 6               # sustained all-black frames needed
MIN_LAP_DIST  = 1.5             # must travel at least this far (m)
MIN_LAP_ANGLE = math.radians(300)  # must have turned ~a full loop
START_RADIUS  = 0.15            # must be back within this of the start point (m)

# Geometry / odometry
r  = 0.0201
d  = 0.052
dt = timestep / 1000.0
total_distance = 0.0
total_angle    = 0.0
x = 0.0
y = 0.0

start_counter  = 0
finish_counter = 0
last_pos = 0.0

def clamp(v):
    return max(-MAX_SPEED, min(MAX_SPEED, v))

while robot.step(timestep) != -1:
    left_val, mid_val, right_val = [g[i].getValue() for i in range(3)]

    # How strongly each sensor sees black (0 = on white)
    pl = max(0.0, THRESH - left_val)
    pm = max(0.0, THRESH - mid_val)
    pr = max(0.0, THRESH - right_val)
    psum = pl + pm + pr

    start_counter += 1

    if start_counter < 30:
        phildot = phirdot = BASE
    else:
        all_black = (pl > 0 and pm > 0 and pr > 0)

        # A REAL finish must satisfy ALL of these at once, so a mid-track
        # crossing or a sharp curve can never be mistaken for the finish:
        lap_done = (total_distance > MIN_LAP_DIST
                    and abs(total_angle) > MIN_LAP_ANGLE
                    and math.hypot(x, y) < START_RADIUS)

        if ENABLE_FINISH and all_black and lap_done:
            finish_counter += 1
        else:
            finish_counter = 0

        if finish_counter >= FINISH_FRAMES:
            leftMotor.setVelocity(0)
            rightMotor.setVelocity(0)
            print("=== FINISHED ===")
            print(f"Total distance: {total_distance:.4f} m")
            print(f"Total angle: {total_angle * 180 / math.pi:.1f} degrees")
            break

        if psum > 0:
            pos = (pr - pl) / psum          # -1 = line left, 0 = centered, +1 = right
            last_pos = pos
            turn = KP * BASE * pos
            phildot = clamp(BASE + turn)
            phirdot = clamp(BASE - turn)
        else:
            # line lost -> pivot toward where we last saw it
            if last_pos >= 0:
                phildot, phirdot =  SEARCH, -SEARCH
            else:
                phildot, phirdot = -SEARCH,  SEARCH

    # Odometry: distance, heading, and x/y position
    v = (r * phildot + r * phirdot) / 2.0
    w = (r * phirdot - r * phildot) / d
    total_distance += v * dt
    total_angle    += w * dt
    x += v * math.cos(total_angle) * dt
    y += v * math.sin(total_angle) * dt

    # Debug: watch these when the robot returns to the Start Line
    if start_counter % 25 == 0:
        print(f"L={left_val:.0f} M={mid_val:.0f} R={right_val:.0f} | "
              f"dist={total_distance:.3f}m ang={total_angle * 180 / math.pi:.1f} "
              f"pos=({x:.2f},{y:.2f})")

    leftMotor.setVelocity(phildot)
    rightMotor.setVelocity(phirdot)
