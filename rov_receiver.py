"""
KRAKEN ROV - Raspberry Pi 5 Receiver
Receives UDP packets from the laptop station and sends thruster + gripper
commands to the Arduino Mega over serial.

How the Pi decides what to do (checked every loop, 50 times a second):

  packets arriving + pilot pressing something        -> MANUAL    pilot drives the thrusters
  packets arriving + all sticks centered             -> IDLE      watchdog: ROV stops and stays where it is
  packets arriving + station says "no controller"    -> FAILSAFE  reason: CONTROLLER_LOST
  the Ethernet cable is dead (cut, or ESC on station)-> FAILSAFE  reason: CABLE_LOST  (ROV goes to the surface)
  no station heard since this program started        -> FAILSAFE  reason: WAITING_FOR_STATION  (thrusters stopped)

Leaving FAILSAFE: a packet from the station + controller back + ALL sticks centered -> IDLE.

How the Pi knows the cable is dead: it asks its own Ethernet port (cable_alive()). No packet timer.
If the cable is fine but the station is silent (laptop frozen, program closed), the Pi stops sending to the
Mega, and the Mega's own 0.5 s watchdog stops the thrusters.

Commands from the station keyboard: restart this program (F9), reboot the Pi (F10 twice).

Run: pip install pyserial      (kraken-receiver.service starts this program when the Pi boots)
"""

import socket                   # receives UDP packets over the tether
import json                     # converts the received text back to Python data
import os                       # restarts this program, joins file paths
import sys                      # path of Python and of this program (for the restart)
import subprocess               # runs the reboot command
import tempfile                 # folder for the pretend cable file (one-laptop test)
import time                     # loop timing
import math                     # isfinite() to catch NaN / inf values

try:
    import serial               # talks to the Arduino Mega over USB
except ImportError:
    serial = None               # allows a dry run without pyserial installed

# ---------------- NETWORK SETUP ----------------
LOCAL_TEST = True               # True = test on one laptop (127.0.0.1), False = real Pi on the tether
PI_IP = "127.0.0.1" if LOCAL_TEST else "192.168.2.1"   # Pi's Ethernet address (same as station's PI_IP)
PORT = 5005                     # same port the station sends to
TELEMETRY_PORT = 5006           # port on the laptop we send status back to
CABLE_PORT = "eth0"             # the Pi's Ethernet port with the tether (see them all: ls /sys/class/net)
CABLE_FILE = (os.path.join(tempfile.gettempdir(), "kraken_cable.txt") if LOCAL_TEST   # pretend cable, written by the station
              else f"/sys/class/net/{CABLE_PORT}/carrier")   # Linux writes 1 here = cable alive, 0 = dead

# ---------------- SERIAL SETUP ----------------
SERIAL_PORT = "/dev/ttyACM0"    # Arduino Mega (check with: ls /dev/ttyACM*)
BAUD = 115200                   # must match Serial.begin() on the Mega

# ---------------- TIMING ----------------
LOOP_HZ = 50                    # control loop rate (same as station)
TELEMETRY_EVERY = 0.1           # send status to station every 100 ms

# ---------------- THRUSTERS ----------------
NUM_THRUSTERS = 6               # T1..T4 horizontal, T5..T6 vertical (same order as station)
VERTICAL = [4, 5]               # list indices of T5, T6
PWM_CENTER = 1500               # µs = stop
PWM_RANGE = 500                 # ±500 µs -> 1000..2000 µs (lower it to limit power)
NEUTRAL_LIMIT = 0.05            # sticks count as "centered" below this

# ---------------- FAILSAFE ----------------
FAILSAFE_ACTION = "HOLD"        # "HOLD" = stop and stay, "SURFACE" = go up  (team decides later)
CABLE_ACTION = "SURFACE"        # same choices, but only for a dead cable (reason CABLE_LOST)
SURFACE_THRUST = 0.3            # vertical power used to go up in SURFACE (0..1)
SURFACED_DEPTH = 0.1            # m, stop pushing up when shallower than this (needs the depth sensor)

# ---------------- STATES ----------------
MANUAL = "MANUAL"               # pilot is driving
IDLE = "IDLE"                   # pilot let go of everything -> stop and stay
FAILSAFE = "FAILSAFE"           # link or controller lost

# ---------------- LINK WITH THE STATION ----------------
NEVER = "NEVER"                 # no packet since this program started -> don't surface (ROV may be on the table)
UP = "UP"                       # station heard, cable alive
DOWN = "DOWN"                   # cable died after we had a link -> stays DOWN until a new packet arrives

# Create UDP socket and bind it to the Pi's tether address,
# so we only listen to packets coming through the tether.
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)    # IPv4 + UDP socket
try:
    sock.bind((PI_IP, PORT))                               # listen only on the tether
except OSError as e:                                       # normal while the Pi boots without the cable: the service tries again
    print(f"Can't listen on {PI_IP}:{PORT} ({e}). Tether plugged in? Static IP set?")
    raise SystemExit(1)
if not LOCAL_TEST and not os.path.exists(CABLE_FILE):      # wrong port name -> we could never see a dead cable
    print(f"Ethernet port '{CABLE_PORT}' not found. Ports on this Pi: {os.listdir('/sys/class/net')}. Fix CABLE_PORT.")
    raise SystemExit(1)
sock.setblocking(False)                                    # never wait, we read all waiting packets each loop

# =============================================================
#   ARDUINO CONNECTION
# =============================================================
ser = None                                             # serial port to the Mega (None = dry run)
if serial is None:
    print("pyserial not installed -> DRY RUN (printing commands only)")
else:
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0)   # timeout=0 -> never blocks
        time.sleep(2)                                       # Mega resets when the port opens
        print(f"Arduino connected on {SERIAL_PORT}")
    except serial.SerialException as e:
        print(f"Arduino not found ({e}) -> DRY RUN")

# =============================================================
#   HELPERS
# =============================================================
def clamp(v):                                          # keep a value inside -1..+1
    v = float(v)
    if not math.isfinite(v): return 0.0                # NaN or inf -> 0 (stop), never full power
    return max(-1.0, min(1.0, v))

def to_pwm(v):                                         # -1..+1 -> 1000..2000 µs
    return int(PWM_CENTER + clamp(v) * PWM_RANGE)

def is_neutral(thrusters):                             # pilot sticks are centered
    return all(abs(t) < NEUTRAL_LIMIT for t in thrusters)

def cable_alive():                                     # is the tether plugged in and alive at both ends?
    try:
        with open(CABLE_FILE) as f:
            return f.read().strip() != "0"             # 1 = alive, 0 = dead
    except OSError:
        return False                                   # port switched off -> dead

COMMANDS = ("restart", "reboot")
def parse_command(data):                               # {"cmd": "restart"} -> "restart", any other packet -> None
    try:
        command = json.loads(data.decode()).get("cmd")
    except (ValueError, AttributeError):
        return None
    return command if command in COMMANDS else None

def parse_packet(data):                                # station packet -> dict, or None if broken
    """Required: "t" (6 thruster values), "g" (2 gripper values).
    Optional: "s" sequence number, "c" controller connected (1 / 0).
    If the station does not send "c", we assume the controller is connected."""
    try:
        p = json.loads(data.decode())                  # bytes -> text -> Python dict
        t = [clamp(x) for x in p["t"]]                 # 6 thruster values, cleaned
        g = [int(x) for x in p["g"]]                   # 2 gripper values
        if len(t) != NUM_THRUSTERS or len(g) != 2:
            return None                                # wrong size -> ignore
        controller = 1 if p.get("c", 1) else 0         # 1 = controller connected (default)
        return {"t": t, "g": g, "s": p.get("s"), "c": controller}
    except (ValueError, KeyError, TypeError):
        return None                                    # ignore broken packets, never crash

# =============================================================
#   ARDUINO SEND / RECEIVE
# =============================================================
last_tx_line = None                                    # last command printed in dry run
def send_to_arduino(thrusters, grippers):              # send one command to the Mega
    global last_tx_line
    line = "T," + ",".join(str(to_pwm(v)) for v in thrusters) + "\n"   # T,1500,1500,...
    line += "G," + ",".join(str(g) for g in grippers) + "\n"           # G,0,1
    if ser:
        try:
            ser.write(line.encode())                   # send to the Mega
        except serial.SerialException:
            pass                                       # keep running, retry next loop
    elif line != last_tx_line:                         # dry run: print only when the command changes
        print("TX |", line.replace("\n", "  "))
        last_tx_line = line

rx_buffer = b""                                        # bytes from the Mega not yet split into lines
def read_depth():                                      # newest depth (m) the Mega reported, or None
    global rx_buffer
    if not ser:
        return None
    depth = None
    try:
        rx_buffer += ser.read(ser.in_waiting or 1)     # read whatever arrived
    except serial.SerialException:
        return None
    while b"\n" in rx_buffer:                          # handle every complete line
        line, rx_buffer = rx_buffer.split(b"\n", 1)
        if line.startswith(b"#"):                      # message for humans (Mega state, gripper stopped...)
            print("MEGA |", line.decode(errors="ignore").strip())
        parts = line.decode(errors="ignore").strip().split(",")
        if len(parts) == 2 and parts[0] == "D":        # depth line: D,1.23
            try:
                depth = float(parts[1])
            except ValueError:
                pass
    return depth

# =============================================================
#   COMMANDS FROM THE STATION KEYBOARD
# =============================================================
def run_command(command, grippers):                    # "restart" or "reboot"
    send_to_arduino([0.0] * NUM_THRUSTERS, grippers)   # stop the thrusters first
    if command == "restart":
        print("RESTART: starting this program again...", flush=True)
        sock.close()                                   # free the port and the Mega for the new copy
        if ser: ser.close()
        if os.name == "nt":                            # Windows (one-laptop test only)
            subprocess.Popen([sys.executable] + sys.argv)
            os._exit(0)
        os.execv(sys.executable, [sys.executable] + sys.argv)   # replace this program with a fresh copy, never returns
    if LOCAL_TEST:                                     # one-laptop test: never reboot the laptop
        print("REBOOT: LOCAL_TEST is on, so nothing is rebooted")
        return
    print("REBOOT: rebooting the Pi...", flush=True)
    result = subprocess.run(["sudo", "-n", "reboot"], capture_output=True, text=True)
    if result.returncode == 0:
        raise SystemExit                               # leave through "finally" in main()
    print(f"REBOOT FAILED: {result.stderr.strip()}")   # e.g. sudo wants a password -> keep running

# =============================================================
#   DECIDE THE STATE  (watchdog + failsafe)
# =============================================================
def decide_state(state, link, controller_ok, sticks_centered):   # returns (new state, reason)
    if link == NEVER:                                  # no station heard yet
        return FAILSAFE, "WAITING_FOR_STATION"
    if link == DOWN:                                   # the cable is dead, or no packet since it came back
        return FAILSAFE, "CABLE_LOST"
    if not controller_ok:                              # packets arriving, but station has no controller
        return FAILSAFE, "CONTROLLER_LOST"
    if state == FAILSAFE and not sticks_centered:      # everything is back, but sticks are pushed
        return FAILSAFE, "CENTER_THE_STICKS"           # wait, so the ROV doesn't jump on reconnect
    if sticks_centered:                                # pilot is not pressing anything
        return IDLE, "NO_INPUT"                        # watchdog: stop and stay
    return MANUAL, "PILOT"                             # pilot is driving

# =============================================================
#   THRUSTER OUTPUTS PER STATE
# =============================================================
def depth_control(target_depth, depth):                # vertical power to keep target_depth
    """EMPTY FOR NOW -> 0 (vertical thrusters off).
    Later: PID with gains from MATLAB, or move this job to the Arduino.
    The GUI "go to depth X" feature will also use this function."""
    return 0.0

def surface_control(depth):                            # vertical power to go up
    if depth is not None and depth <= SURFACED_DEPTH:  # already at the surface
        return 0.0
    return SURFACE_THRUST                              # + = up (same as station R1)

def compute_thrusters(state, reason, pilot_t, depth, target_depth):   # state + reason -> 6 thruster values
    if state == MANUAL:
        return list(pilot_t)                           # pilot values, unchanged

    thrusters = [0.0] * NUM_THRUSTERS                  # IDLE and FAILSAFE: horizontal stopped
    action = CABLE_ACTION if reason == "CABLE_LOST" else FAILSAFE_ACTION   # a dead cable has its own action
    if reason == "WAITING_FOR_STATION": action = "HOLD"   # never spin on the table before the station connects
    if state == FAILSAFE and action == "SURFACE":
        vertical = surface_control(depth)              # go up
    else:
        vertical = depth_control(target_depth, depth)  # stay at this depth (0 until PID is added)
    for i in VERTICAL:
        thrusters[i] = vertical
    return thrusters

# =============================================================
#   MAIN
# =============================================================
def main():
    state, reason = FAILSAFE, "STARTUP"                # start safe: wait for link + centered sticks
    pilot = {"t": [0.0] * NUM_THRUSTERS, "g": [0, 0], "c": 1}   # latest pilot command (kept until a new one)
    link = NEVER                                       # NEVER / UP / DOWN, see LINK WITH THE STATION
    last_seq = None                                    # sequence number of the last packet
    station_addr = None                                # filled from the first packet
    depth = None                                       # latest depth from the Mega (None = no sensor yet)
    target_depth = None                                # depth to stay at (set when we stop)
    last_telemetry = 0.0
    last_rx = None                                     # last printed received packet

    dt = 1.0 / LOOP_HZ                                 # 0.02 s
    next_tick = time.monotonic()
    print(f"Listening on {PI_IP}:{PORT}  |  FAILSAFE_ACTION = {FAILSAFE_ACTION}  |  CABLE_ACTION = {CABLE_ACTION}  (Ctrl+C to stop)")

    try:
        while True:
            now = time.monotonic()

            # ---------- 1. RECEIVE: keep only the newest valid packet ----------
            new_packet, command = False, None
            while True:
                try:
                    data, addr = sock.recvfrom(1024)
                except BlockingIOError:
                    break                              # no more packets waiting
                except ConnectionResetError:
                    continue                           # Windows: telemetry port closed, ignore
                command = parse_command(data) or command   # restart / reboot asked?
                pkt = parse_packet(data)
                if pkt is None:
                    continue                           # broken packet -> ignore
                if pkt["s"] is not None and last_seq is not None:
                    if 0 <= last_seq - pkt["s"] < 1000:   # old/duplicate (big gap = station restarted)
                        continue
                last_seq = pkt["s"]
                station_addr = addr[0]
                pilot = pkt                            # newest command replaces the old one
                new_packet = True
                link = UP                              # we hear the station

                shown = (tuple(round(t, 1) for t in pkt["t"]), tuple(pkt["g"]))   # print only on change
                if shown != last_rx:
                    t_str = " , ".join(f"T{i+1} = {t}" for i, t in enumerate(shown[0]))
                    print(f"RX | {t_str} | G1 = {pkt['g'][0]} , G2 = {pkt['g'][1]}")
                    last_rx = shown

            if link == UP and not cable_alive():       # the cable just died
                link = DOWN
            if command:
                run_command(command, pilot["g"])

            # ---------- 2. SENSORS ----------
            new_depth = read_depth()
            if new_depth is not None:
                depth = new_depth

            # ---------- 3. STATE ----------
            controller_ok = pilot["c"] == 1                       # station still has the controller?
            sticks_centered = is_neutral(pilot["t"])              # pilot pressing anything?

            old_state, old_reason = state, reason
            state, reason = decide_state(state, link, controller_ok, sticks_centered)

            if state != old_state:                     # just entered a new state
                if state in (IDLE, FAILSAFE):
                    target_depth = depth               # remember where we stopped
                d_str = f"{depth:.2f} m" if depth is not None else "no depth sensor"
                print(f"STATE: {old_state} -> {state}  ({reason}, {d_str})")
            elif reason != old_reason:                 # same state, different reason
                print(f"STATE: {state}  ({old_reason} -> {reason})")
                if old_reason == "CABLE_LOST":
                    target_depth = depth               # we moved up while the cable was dead: hold here, don't dive back

            # ---------- 4. OUTPUTS ----------
            thrusters = compute_thrusters(state, reason, pilot["t"], depth, target_depth)
            grippers = pilot["g"]                      # FAILSAFE keeps the last gripper command
            if new_packet or link != UP:               # cable alive but no new packet -> send nothing, so the Mega's
                send_to_arduino(thrusters, grippers)   # 0.5 s watchdog stops the thrusters if the laptop is frozen

            # ---------- 5. TELEMETRY back to station ----------
            if station_addr and now - last_telemetry >= TELEMETRY_EVERY:
                status = {"state": state, "reason": reason, "link": link == UP, "ack": last_seq,
                          "depth": None if depth is None else round(depth, 2)}
                try:
                    sock.sendto(json.dumps(status).encode(), (station_addr, TELEMETRY_PORT))
                except OSError:
                    pass
                last_telemetry = now

            # ---------- 6. FIXED-RATE SLEEP (no busy loop) ----------
            next_tick += dt
            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_tick = time.monotonic()           # we fell behind, resync

    except KeyboardInterrupt:
        pass
    finally:
        send_to_arduino([0.0] * NUM_THRUSTERS, pilot["g"])   # never leave thrusters spinning
        sock.close()
        print("Receiver stopped, thrusters off.")


if __name__ == "__main__":
    main()

# =============================================================
#   FAILSAFE CHECKLIST  (add one at a time, test, understand, tick)
# =============================================================
# [x] Input validation: clamp() turns NaN / inf into 0
# [ ] Input validation: check "d" (target depth) when the GUI depth feature is added
# [ ] Sender check: ignore packets from any address other than the station
# [ ] Depth sensor: detect stale or impossible readings, don't run the PID on bad depth
# [ ] Pi -> Mega serial: count write failures, reopen the port, flag "serial dead"
# [x] Mega-side watchdog: no "T," line for ~500 ms -> all ESCs to 1500 µs  (also covers a frozen laptop now)
# [x] Start on boot + restart after a crash: kraken-receiver.service
# [ ] Crash / shutdown: handle SIGTERM, try/except per loop, send stop several times
# [x] Leaving FAILSAFE needs centered sticks
# [x] Dead cable (real cut or ESC) -> surface, until a new packet arrives
# [ ] Dead cable: without the depth sensor T5/T6 keep pushing at the surface until the cable is back
# [ ] Output slew limit: no sudden jumps in thruster power
# [ ] Depth limits: max depth, clamp target_depth, stop vertical thrust once surfaced (partly done in surface_control)
# [ ] Loop timing: use the real dt, flag repeated overruns
# [ ] Hardware signals: leak, low voltage, over-current, over-temperature + "fault" reason in telemetry
# [ ] Grippers: decide what they do in a long FAILSAFE (now: keep last command)

# =============================================================
#   CHANGE LOG  (newest first)
# =============================================================
# 2026-12-22  Update 2: real tether cut, no packet timer, restart, reboot
#   - LINK_LOST, KILL_SWITCH and LINK_TIMEOUT are gone. One reason replaces them: CABLE_LOST -> surface (CABLE_ACTION)
#   - new cable_alive(): reads the Ethernet port. New link states: NEVER, UP, DOWN
#   - the Mega gets a line only when a new packet arrives (or while the link is NEVER / DOWN)
#   - new parse_command() + run_command(): restart this program, reboot the Pi
#   - read_depth(): also prints the Mega's "#" messages, so a stop by the Mega is visible here
#
# 2026-12-22  Update 1: keyboard kill switch  (replaced by Update 2)
#   - new failsafe reason KILL_SWITCH, separate from LINK_LOST. New setting: KILL_ACTION = "SURFACE"
#   - parse_packet(): reads the new "k" value (missing = 0, so an older station still works)
#   - decide_state(): new input 'killed', checked before everything else
#   - compute_thrusters(): new input 'reason', so the kill switch can surface while LINK_LOST still holds
#   - main(): reads "k", and after a kill it holds the NEW depth instead of the depth from before the kill
