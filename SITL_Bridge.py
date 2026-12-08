# SITL Bridge - eavesdrops on ArduPilot and gossips to Simulink
# ArduPilot -> MAVProxy (udp 14551) -> this script -> Simulink (udp 9003)
# Packet: [time_s, armed, mode, nav_pitch_rad, nav_roll_rad, mnvr, vair_cmd] as 7 little-endian doubles
# Runs alongside the mission script (tcp 5762), they don't fight over anything
# This is an AI generated code, adding comments where needed. Not cross checking everything as figuring out the exact
# data formatting is not needed to know. Only if it works.
# BUT: Read this in detail for future purposes.
from pymavlink import mavutil
import socket, struct, math

SIMULINK = ('127.0.0.1', 9003)

mav = mavutil.mavlink_connection('udp:127.0.0.1:14551') # This comes from official Ardupilot GitHub - check my documentation for link
print("Bridge: waiting for ArduPilot to say hi...")
mav.wait_heartbeat()
print(f"Bridge: connected to system {mav.target_system}. We're in.")

# Politely ask for NAV_CONTROLLER_OUTPUT (msg 62) at 40 Hz - that's where TECS keeps its pitch demand
# Also ask for VFR_HUD (msg 74) at 40 Hz - that's ArduPilot's own airspeed reading
# 40 Hz (an interval of 25 ms) and not 50: with SCHED_LOOP_RATE = 50 ArduPilot refuses anything faster
# ("Requested rate for message ID 62 too fast", GCS_Common.cpp cap_message_interval). The old 50 Hz
# request was refused every time, which is why the packets came at MAVProxy's own 4 Hz
RATE_US = 25000
def ask_for_rate():
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                              62, RATE_US, 0, 0, 0, 0, 0)
    mav.mav.command_long_send(mav.target_system, mav.target_component,
                              mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                              74, RATE_US, 0, 0, 0, 0, 0)
ask_for_rate()
# 62 - the whole structure in GitHub is:

# typedef struct __mavlink_nav_controller_output_t
# {
#  float nav_roll; /*< Current desired roll in degrees*/
#  float nav_pitch; /*< Current desired pitch in degrees*/
#  float alt_error; /*< Current altitude error in meters*/
#  float aspd_error; /*< Current airspeed error in meters/second*/
#  float xtrack_error; /*< Current crosstrack error on x-y plane in meters*/
#  int16_t nav_bearing; /*< Current desired heading in degrees*/
#  int16_t target_bearing; /*< Bearing to current MISSION/target in degrees*/
#  uint16_t wp_dist; /*< Distance to active MISSION in meters*/
# } mavlink_nav_controller_output_t;

# The airspeed TECS wants is not sent directly. ArduPlane only sends the airspeed ERROR:
#   aspd_error = (TECS target airspeed - ArduPilot's airspeed) * 100   -> cm/s, not m/s as the docs say
#   (ArduPlane/GCS_MAVLink_Plane.cpp, send_nav_controller_output: "incorrect units; see PR#7933")
# So: airspeed command = VFR_HUD airspeed + aspd_error/100. The error is only recomputed at 10 Hz
# and the airspeed reading is noisy, so the result is smoothed a little: every new value only
# moves the command by VCMD_ALPHA of the way (0.05 at 40 Hz is a time constant of about 0.5 s)
VCMD_ALPHA = 0.05
# Right after a mode change TECS has no airspeed target yet, so the first packet works out to about 0 m/s.
# In the first INDI run that became the airspeed command at hand over. Anything below this is thrown away
VCMD_MIN = 5.0

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
armed = 0.0
mode = 0.0      # ArduPlane: 0 MANUAL, 5 FBWA, 6 FBWB, 7 CRUISE, 10 AUTO, 11 RTL, 13 TAKEOFF
mnvr = 0.0      # whatever the Lua script shouts via gcs:send_named_float("MNVR", x)
nav_pitch = 0.0 # last TECS pitch demand (rad)
nav_roll = 0.0  # last L1 roll demand (rad)
airspeed = None # last VFR_HUD airspeed (m/s), None until the first one arrives
vair_cmd = None # smoothed airspeed command (m/s), None until it can be computed
nav_count = 0   # NAV_CONTROLLER_OUTPUT packets since the last heartbeat (heartbeats are 1 Hz, so this is the rate)
asks = 0        # how many times the rate request was repeated since the last time in MANUAL

while True:
    msg = mav.recv_match(type=['NAV_CONTROLLER_OUTPUT', 'HEARTBEAT', 'NAMED_VALUE_FLOAT', 'VFR_HUD'],
                         blocking=True)
    kind = msg.get_type()

    if kind == 'HEARTBEAT':
        if msg.get_srcSystem() != mav.target_system:
            continue    # not the plane, probably the GCS talking to itself
        armed = 1.0 if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED else 0.0
        mode = float(msg.custom_mode)
        if mode == 0:
            vair_cmd = None     # MANUAL: forget the old airspeed command so the next hand over starts clean
            asks = 0
        elif nav_count < 20:
            # flying a TECS mode but the packets are slow: say so, and ask again (3 times at most)
            print(f"Bridge: only {nav_count} command packets in the last second")
            if asks < 3:
                ask_for_rate()
                asks += 1
        nav_count = 0
        # ArduPlane does NOT send NAV_CONTROLLER_OUTPUT in MANUAL, so without this packet
        # Simulink would never hear that the mode went back to MANUAL (or that we disarmed)
        if vair_cmd is None and mode != 0:
            continue    # no airspeed command yet: wait for the first NAV_CONTROLLER_OUTPUT packet instead
        pkt = struct.pack('<7d', msg._timestamp, armed, mode, nav_pitch, nav_roll, mnvr,
                          vair_cmd if vair_cmd is not None else 0.0)
        sock.sendto(pkt, SIMULINK)
        continue

    if kind == 'VFR_HUD':
        airspeed = msg.airspeed
        continue

    if kind == 'NAMED_VALUE_FLOAT':
        if msg.name.strip('\x00') == 'MNVR':
            mnvr = msg.value
        continue

    # NAV_CONTROLLER_OUTPUT: the good stuff. Comes in degrees, Simulink wants radians
    nav_pitch = math.radians(msg.nav_pitch)
    nav_roll = math.radians(msg.nav_roll)
    if airspeed is None:
        continue        # no airspeed reading yet, so no airspeed command yet. Next one will have it
    nav_count += 1
    raw = airspeed + msg.aspd_error/100.0
    if raw < VCMD_MIN:
        continue        # TECS has no airspeed target yet, see VCMD_MIN
    if vair_cmd is None:
        vair_cmd = raw
    else:
        vair_cmd = vair_cmd + VCMD_ALPHA*(raw - vair_cmd)
    pkt = struct.pack('<7d', msg._timestamp, armed, mode, nav_pitch, nav_roll, mnvr, vair_cmd)
    sock.sendto(pkt, SIMULINK)