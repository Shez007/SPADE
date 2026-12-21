"""SPADE Pi node. Read-only telemetry works with the Python standard library."""
from studio_navigation import frontier_goals, yaw
import argparse
import collections
import getpass
import json
import math
import os
import pathlib
import ssl
import time
import urllib.error
import urllib.parse
import urllib.request
import base64
import zlib
import math as _math
import re
import shutil
import struct
import subprocess
import sys
import threading
import wave

CONFIG = pathlib.Path(os.environ.get("SPADE_EDGE_CONFIG", "~/.config/spade/edge.json")).expanduser()
THERMAL = pathlib.Path("/sys/class/thermal/thermal_zone0/temp")
LISTEN_IDS = range(0x30, 0x39)       # WonderEcho chat IDs: "Spade, listen"
VOICE_STOP = 0x09
SERVICES = ["spade-nav", "spade-nav2", "spade-voice", "spade-body", "spade-edge", "spade-camera"]
HEARD_WAV = "/tmp/spade_heard.wav"

# ---------- voice: microphone, cue, recording, speech-to-text (all on the Pi; audio never leaves it) ----------
def find_mic(listing=None):
    """ALSA device for the PS3 Eye (or SPADE_MIC). Falls back to the default device."""
    if os.environ.get("SPADE_MIC"): return os.environ["SPADE_MIC"]
    if listing is None:
        try: listing = subprocess.run(["arecord", "-l"], capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.TimeoutExpired): return "default"
    for line in listing.splitlines():
        m = re.match(r"card (\d+): (\S+) \[([^\]]*)\], device (\d+):", line)
        if m and re.search(r"camera|ps3|eye|ov534", m.group(2) + " " + m.group(3), re.I):
            return "plughw:CARD=%s,DEV=%s" % (m.group(2), m.group(4))
    return "default"

def beep(seconds=0.12, hz=880):
    """Short 'I'm listening' cue through the robot speaker."""
    path = "/tmp/spade_beep.wav"
    try:
        if not os.path.exists(path):
            with wave.open(path, "wb") as w:
                w.setnchannels(1); w.setsampwidth(2); w.setframerate(16000)
                n = int(16000 * seconds)
                w.writeframes(b"".join(struct.pack("<h", int(9000 * _math.sin(2 * _math.pi * hz * i / 16000) * min(1, (n - i) / 400))) for i in range(n)))
        subprocess.run(["aplay", "-q", path], timeout=3)
    except (OSError, subprocess.TimeoutExpired): pass

def record(path, seconds, cancel, device=None):
    """Record mono 16 kHz speech; returns False if cancelled (e.g. "stop" was said)."""
    proc = subprocess.Popen(["arecord", "-q", "-D", device or find_mic(), "-f", "S16_LE", "-r", "16000", "-c", "1", "-d", str(int(seconds)), path],
                            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    while proc.poll() is None:
        if cancel.wait(0.1):
            proc.terminate(); proc.wait(timeout=3); return False
    if proc.returncode != 0:
        raise RuntimeError("Microphone failed: " + (proc.stderr.read().decode(errors="replace").strip().splitlines() or ["no detail"])[-1][:120])
    return True

_whisper = None
def transcribe(path):
    """Speech to text on the Pi: faster-whisper if installed, else whisper.cpp; '' when nothing was said."""
    global _whisper
    try:
        from faster_whisper import WhisperModel
        if _whisper is None:
            _whisper = WhisperModel(os.environ.get("SPADE_WHISPER_MODEL", "base.en"), device="cpu", compute_type="int8")
        segments, _ = _whisper.transcribe(path, language="en", beam_size=1, vad_filter=True)
        return " ".join(s.text.strip() for s in segments).strip()
    except ImportError:
        pass
    home = pathlib.Path.home()
    binary = shutil.which("whisper-cli") or next((str(p) for p in [home / "whisper.cpp/build/bin/whisper-cli", home / "whisper.cpp/main"] if p.exists()), None)
    model = pathlib.Path(os.environ.get("SPADE_WHISPER_CPP_MODEL", str(home / "whisper.cpp/models/ggml-base.en.bin")))
    if binary and model.exists():
        out = subprocess.run([binary, "-m", str(model), "-f", path, "-nt", "-np", "-l", "en"], capture_output=True, text=True, timeout=60).stdout
        return re.sub(r"\[[^\]]*\]|\([^)]*\)", "", out).strip()   # drop [BLANK_AUDIO], (music) and the like
    raise RuntimeError("No speech recogniser on the Pi. Install one: pip install faster-whisper")

# Li-ion pack voltage → %, resting-voltage curve per cell. SPADE_BATTERY_CELLS sets the cell count (default 3 = 11.1 V pack, e.g. 3S6P 18650).
BATTERY_CURVE=[(3.30,0),(3.50,5),(3.60,12),(3.70,30),(3.75,45),(3.80,55),(3.85,65),(3.95,80),(4.05,90),(4.20,100)]
def battery_percent(volts,cells=None):
    cells=cells or int(os.environ.get("SPADE_BATTERY_CELLS","3") or 3)
    if not volts or cells<1:return None
    v=volts/cells
    if v<2.5 or v>4.5:return None
    if v<=BATTERY_CURVE[0][0]:return 0
    for (v0,p0),(v1,p1) in zip(BATTERY_CURVE,BATTERY_CURVE[1:]):
        if v<=v1:return round(p0+(p1-p0)*(v-v0)/(v1-v0))
    return 100

def encode_grid(width,height,data,resolution,ox,oy,max_cells=240):
    """SLAM occupancy grid → small picture for the app: 0 unknown, 1 free, 2 wall; downsampled to at most max_cells a side."""
    if width<=0 or height<=0 or len(data)<width*height:return None
    k=max(1,math.ceil(max(width,height)/max_cells));w=math.ceil(width/k);h=math.ceil(height/k)
    out=bytearray(w*h)
    for y in range(height):
        row=y*width;oy_=(y//k)*w
        for x in range(width):
            v=data[row+x]
            if v<0:continue
            i=oy_+x//k
            if v>=65:out[i]=2
            elif out[i]==0:out[i]=1
    return {"w":w,"h":h,"res":resolution*k,"ox":ox,"oy":oy,"data":base64.b64encode(zlib.compress(bytes(out),6)).decode()}

def service_states(output=None):
    """systemd --user state of SPADE's Pi services: active / inactive / failed / activating / not-installed."""
    if output is None:
        try:
            output = subprocess.run(["systemctl", "--user", "show", "-p", "Id,LoadState,ActiveState", *[s + ".service" for s in SERVICES]],
                                    capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.TimeoutExpired): return {}
    states = {}
    for block in output.strip().split("\n\n"):
        v = dict(line.split("=", 1) for line in block.splitlines() if "=" in line)
        name = v.get("Id", "").removesuffix(".service")
        if name in SERVICES:
            states[name] = "not-installed" if v.get("LoadState") == "not-found" else v.get("ActiveState", "unknown")
    return states

def post(url, route, body, token=""):
    request = urllib.request.Request(url + "/api/" + route, json.dumps(body).encode(),
        {"Content-Type": "application/json", "Authorization": "Bearer " + token})
    with urllib.request.urlopen(request, timeout=4, context=ssl.create_default_context()) as response:
        return json.load(response)

def pair(url):
    url = url.rstrip("/")
    parsed = urllib.parse.urlsplit(url)
    if parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path or not parsed.hostname:
        raise ValueError("Use the private HTTPS origin of the PC.")
    if parsed.scheme != "https" and not (parsed.scheme == "http" and parsed.hostname in ("localhost", "127.0.0.1")):
        raise ValueError("Use HTTPS for a network connection.")
    code = getpass.getpass("Pi pairing code: ") if sys.stdin.isatty() else sys.stdin.readline().strip()  # SPADE Connect pipes it in
    result = post(url, "redeem", {"code": code, "node": True})
    CONFIG.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with os.fdopen(os.open(str(CONFIG) + ".new", os.O_CREAT | os.O_TRUNC | os.O_WRONLY, 0o600), "w") as f:
        json.dump({"url": url, "token": result["token"]}, f)
    os.replace(str(CONFIG) + ".new", CONFIG)
    print("Paired. Run the edge client to start reporting.")

PLACES_FILE = pathlib.Path.home() / "spade_places.json"

def robot_places():
    """spade_go.py's saved spots ({name: [x, y, theta]} in the map frame), read only, for the app's map."""
    try:
        data = json.loads(PLACES_FILE.read_text())
    except (OSError, ValueError):
        return []
    out = []
    for name, v in list(data.items())[:60] if isinstance(data, dict) else []:
        if isinstance(v, (list, tuple)) and len(v) >= 2 and all(isinstance(n, (int, float)) for n in v[:2]):
            out.append({"name": str(name)[:45], "x": float(v[0]), "y": float(v[1]), "frame": "map"})
    return out

class Edge:
    def __init__(self, ros=False):
        self.fields = {}
        self.last_cpu = None
        self.trail_distance = 0.0
        self.last_pose = None
        self.confirmations = collections.deque(maxlen=32)
        self.pending = {}
        self.visited = collections.deque(maxlen=40)
        self.roam = None
        self.cam_at = 0
        self.frame = None
        self.transport = None
        self.epoch = None
        self.last_link = time.monotonic()
        self.inhibited = True
        self.voice = {"seq": 0, "id": -1}    # latest WonderEcho event (seq counts them)
        self.listen_thread = None
        self.listen_cancel = threading.Event()
        self.services = {}
        self.services_at = 0.0
        self.config = None
        self.map_sent = 0.0                  # last SLAM map stamp sent to the app
        self.pump = None                     # live camera: pushes frames to the hub while the app is watching
        self.pump_until = 0.0
        if ros:
            self.transport = RosBridge(self)

    def put(self, name, value):
        self.fields[name] = (time.monotonic(), value)

    def get(self, name, default=None):
        item = self.fields.get(name)
        return item[1] if item and time.monotonic() - item[0] < 5 else default

    def snapshot(self):
        sample = {k:self.get(k) for k in self.fields}
        sample["temperature"] = None
        if THERMAL.is_file():
            try: sample["temperature"] = float(THERMAL.read_text().strip()) / 1000
            except (ValueError, OSError): pass
        stat = pathlib.Path("/proc/stat")
        if stat.is_file():
            parts = [int(s) for s in stat.read_text().splitlines()[0].split()[1:9]]
            total, idle = sum(parts), sum(parts[3:5])
            if self.last_cpu and total > self.last_cpu[0]:
                sample["cpu"] = round(100 * (1 - (idle-self.last_cpu[1])/(total-self.last_cpu[0])), 1)
            self.last_cpu = total,idle
        try:
            for line in pathlib.Path("/proc/net/wireless").read_text().splitlines()[2:]:
                level = float(line.split()[3].rstrip("."))
                if -140 <= level < 0: sample["wifi"]=level; break
        except (OSError, ValueError, IndexError): pass
        serial_path = os.environ.get("SPADE_SERIAL_DEVICE", "/dev/ttyACM0")
        sample["serial"]="present" if pathlib.Path(serial_path).exists() else "absent"
        sample["markers"]=(self.get("frontiers",[]) or [])+(self.get("returns",[]) or [])
        for field in ("frontiers","returns"): sample.pop(field,None)
        caps = ["scan room"] if self.get("obstacle") is not None else []
        if self.get("camera"): caps.append("look")
        status = self.get("safety", {}) or {}
        if self.transport and status:
            sample.update(controller=True, armed=status.get("armed") is True, stopped=status.get("stopped") is True, docked=status.get("docked") is True)
            allowed = status.get("capabilities", [])
            if isinstance(allowed,list):
                caps.extend(c for c in allowed if c in ("dock","follow","activate patrol","stop","desk companion","intercept door","frontier roam","say",
                    "spin","dance","happy","play dead","look around","take photo","sleep","wake up","wave hello","wave goodbye","high five","turn around"))
                # The body drives to any map point through its waypoint drives, so offer it once I know where I am.
                if "desk companion" in allowed and (self.get("pose") or {}).get("frame")=="map": caps.append("go to point")
                if getattr(self.transport,"nav_ready",lambda:False)() and "navigate waypoint" in allowed:
                    caps.extend(["desk companion","intercept door"])
                    if self.get("frontiers"): caps.append("frontier roam")
                    if "dock waypoint" in allowed: caps.append("dock")
        sample["capabilities"] = caps
        sample.pop("safety",None)
        sample["voice"] = dict(self.voice)
        sample["listening"] = bool(self.listen_thread and self.listen_thread.is_alive())
        if time.monotonic() - self.services_at > 10:
            self.services, self.services_at = service_states(), time.monotonic()
        if self.services: sample["services"] = self.services
        spots = robot_places()
        if spots: sample["robotPlaces"] = spots
        if (isinstance(status.get("capabilities"),list) and "reset home" in status["capabilities"] and status.get("stopped") is True
                and any(p["name"]=="home" for p in spots) and (sample.get("pose") or {}).get("frame")=="map"):
            caps.append("reset home")
        if (self.inhibited or (status.get("stopped") and not getattr(self.transport,"active_nav",None))
                or time.monotonic()-self.fields.get("route",(0,None))[0] > 2.5):
            sample["route"] = []
        return sample

    # ---------- voice ----------
    def on_voice(self, code):
        """A WonderEcho command ID from /voice_command. The hub decides whether "Spade, listen" opens a listen."""
        self.voice = {"seq": self.voice["seq"] + 1, "id": int(code)}
        if code == VOICE_STOP: self.listen_cancel.set()      # "stop" always ends a listen (the body stops motion itself)

    def start_listen(self, request, run_async=True):
        if self.listen_thread and self.listen_thread.is_alive(): return
        self.listen_cancel.clear()
        if run_async:
            self.listen_thread = threading.Thread(target=self.listen, args=(request,), daemon=True); self.listen_thread.start()
        else: self.listen(request)

    def listen(self, request):
        """Beep, record up to ~8 s on the PS3 Eye, transcribe on the Pi, hand the text to the hub (SPADE's normal chat answers it)."""
        result = {"listen": request.get("id"), "text": ""}
        try:
            beep()
            if record(HEARD_WAV, min(15, max(2, int(request.get("seconds", 8)))), self.listen_cancel):
                result["text"] = transcribe(HEARD_WAV)[:400]
            else: result["error"] = "Cancelled"
        except Exception as e:
            result["error"] = str(e)[:160]
        finally:
            try: os.remove(HEARD_WAV)
            except OSError: pass
        if self.config:
            try: post(self.config["url"], "heard", result, self.config["token"])
            except (OSError, ValueError) as err: print("Could not send what I heard:", type(err).__name__, flush=True)
        return result

    def follow_visible(self):
        # Only check an explicit, confirmed follow request. Never start from a detection.
        secret = os.environ.get("SPADE_CAMERA_TOKEN")
        if not secret: return False
        try:
            port = int(os.environ.get("SPADE_CAMERA_PORT","8765"))
            req = urllib.request.Request(f"http://127.0.0.1:{port}/person",
                                         headers={"Authorization":"Bearer "+secret})
            with urllib.request.urlopen(req, timeout=0.9) as response:
                return json.load(response).get("people") == 1
        except (OSError, ValueError, AttributeError):
            return False

    def camera(self, capture=False):
        secret=os.environ.get("SPADE_CAMERA_TOKEN")
        if not secret: return None
        target="http://127.0.0.1:"+str(int(os.environ.get("SPADE_CAMERA_PORT","8765")))
        req=urllib.request.Request(target+("/frame.jpg" if capture else "/status"),headers={"Authorization":"Bearer "+secret})
        try:
            with urllib.request.urlopen(req,timeout=.9) as response:
                if capture:
                    raw=response.read(470001)
                    if len(raw)>470000: raise ValueError("Camera frame exceeds limit")
                    return base64.b64encode(raw).decode()
                data=json.load(response)
                self.put("camera",bool(data.get("camera")));self.put("motion",bool(data.get("motion")))
        except (OSError, ValueError):
            self.put("camera",False)
        return None

    def watch(self, live):
        """The hub says the app is watching: keep a frame pump going (about 10 fps) until it stops asking."""
        if not live or not self.config or not self.get("camera"):return
        self.pump_until=time.monotonic()+2.5
        if self.pump and self.pump.is_alive():return
        self.pump=threading.Thread(target=self.pump_frames,daemon=True);self.pump.start()
    def pump_frames(self, fps=None):
        fps=fps or float(os.environ.get("SPADE_CAMERA_FPS","10") or 10)
        while time.monotonic()<self.pump_until and not self.inhibited:
            started=time.monotonic()
            frame=self.camera(capture=True)
            if frame:
                try:
                    if not post(self.config["url"],"frame-push",{"frame":frame},self.config["token"]).get("live"):break
                except (OSError,ValueError):break
            time.sleep(max(0.0,1/fps-(time.monotonic()-started)))

    def ack(self, id_, state, detail):
        self.confirmations.append({"id": id_, "state": state,"detail":str(detail)[:200]})

    def command(self, j):
        id_,action=j["id"],j["action"]
        if j["expires"]/1000<time.time(): self.ack(id_,"rejected","Intent expired");return
        status=self.get("safety",{}) or {}
        if action=="reset home" and (not status.get("stopped") or (self.get("pose") or {}).get("frame")!="map"):
            self.ack(id_,"rejected","Stop and localize before resetting");return
        if action=="go to point":
            point=j.get("waypoint")
            if not isinstance(point,dict) or point.get("frame")!="map" or (self.get("pose") or {}).get("frame")!="map" or not all(isinstance(point.get(k),(int,float)) and math.isfinite(point[k]) for k in ("x","y")):
                self.ack(id_,"rejected","I need to know where I am on the map first");return
            action="desk companion";j={**j,"action":action}
        native=self.transport and getattr(self.transport,"nav_ready",lambda:False)() and "navigate waypoint" in status.get("capabilities",[])
        if action=="stop":
            self.roam=None
            if self.transport and hasattr(self.transport,"cancel_nav"): self.transport.cancel_nav()
        if action in ("desk companion","intercept door","frontier roam","dock") and native and (action!="dock" or (j.get("waypoint") and "dock waypoint" in status.get("capabilities",[]) and "dock" not in status.get("capabilities",[]))):
            if self.inhibited or status.get("armed") is not True: self.ack(id_,"rejected","Local interlock is closed");return
            if action=="frontier roam":
                self.roam={"id":id_,"started":time.monotonic(),"count":0}
                self.next_frontier()
            else:
                self.transport.navigate(id_,j.get("waypoint"),action)
            return
        if action=="look":
            self.frame=self.camera(capture=True)
            self.ack(id_,"completed" if self.frame else "rejected","Fresh camera frame" if self.frame else "Camera unavailable")
        elif action=="scan room":
            obstacle=self.get("obstacle")
            self.ack(id_,"completed" if obstacle is not None else "rejected",
                f"Nearest LiDAR return {obstacle:.2f} m" if obstacle is not None else "No current scan")
        elif self.transport and (action=="stop" or (
            not self.inhibited and status.get("armed") is True and action in status.get("capabilities",[]))):
            if action=="follow" and (not self.follow_visible() or j["expires"]/1000<time.time()):
                self.ack(id_,"rejected","I need one person clearly visible before following");return
            self.pending[id_]=time.monotonic()+12
            self.transport.send(j)
        else: self.ack(id_,"rejected","Hardware supervisor unavailable or disarmed")

    def next_frontier(self):
        mission=self.roam
        if not mission: return
        if self.inhibited or not (self.get("safety") or {}).get("armed"):
            self.roam=None;self.ack(mission["id"],"rejected","Supervisor disarmed");return
        goals=self.get("frontiers",[]) or []
        goal=next((g for g in goals if all(math.hypot(g["x"]-x,g["y"]-y)>.55 for x,y in self.visited)),None)
        if not goal or mission["count"]>=12 or time.monotonic()-mission["started"]>480:
            self.roam=None;self.ack(mission["id"],"completed" if mission["count"] else "rejected","Explored "+str(mission["count"])+" reachable frontiers");return
        mission["count"]+=1;self.visited.append((goal["x"],goal["y"]))
        self.transport.navigate(mission["id"],goal,"frontier roam")

    def inhibit(self):
        self.roam=None
        self.put("route",[])
        if self.transport:
            if hasattr(self.transport,"cancel_nav"):self.transport.cancel_nav()
            self.transport.send({"id":"link-stop","action":"stop","expires":int(time.time()*1000)+1000})
        self.inhibited=True

    def reply(self, data):
        self.last_link=time.monotonic()
        epoch=data.get("overrideEpoch",0)
        if data.get("locked") or data.get("guestMode") or (self.epoch is not None and epoch!=self.epoch):
            if not self.inhibited or self.epoch!=epoch: self.inhibit()
        else: self.inhibited=False
        self.epoch=epoch
        if data.get("listen") and not self.inhibited:self.start_listen(data["listen"])
        if data.get("command"):self.command(data["command"])

class RosBridge:
    def __init__(self,edge):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry, OccupancyGrid, Path
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from sensor_msgs.msg import LaserScan, BatteryState
        from std_msgs.msg import String, UInt8, UInt16
        rclpy.init()
        self.ros=rclpy;self.node=Node("spade_edge");self.edge=edge;self.String=String
        self.grid=None; self.last_grid=0; self.last_plan=0; self.nav=None; self.active_nav=None
        self.tf=None
        try:
            from tf2_ros import Buffer,TransformListener
            self.tf=Buffer();self.tf_listener=TransformListener(self.tf,self.node)
        except ImportError: pass
        if os.environ.get("SPADE_NAV2")=="1":
            from rclpy.action import ActionClient
            from nav2_msgs.action import NavigateToPose
            self.goal_type=NavigateToPose
            self.nav=ActionClient(self.node,NavigateToPose,"navigate_to_pose")
        self.node.create_subscription(OccupancyGrid,"/map",self.map_update,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.pub=self.node.create_publisher(String,"/spade/intent",10)
        self.node.create_subscription(Path, "/spade_route", self.route, 1)
        self.node.create_subscription(Path, "/plan", self.nav_plan, 1)
        self.node.create_subscription(Odometry,"/odom",self.pose,qos_profile_sensor_data)
        self.node.create_subscription(LaserScan,"/scan",self.scan,qos_profile_sensor_data)
        self.node.create_subscription(BatteryState,"/battery_state",self.battery,qos_profile_sensor_data)
        # Hiwonder RRC board: battery voltage in millivolts (UInt16). Override with SPADE_BATTERY_TOPIC.
        self.node.create_subscription(UInt16,os.environ.get("SPADE_BATTERY_TOPIC","/ros_robot_controller/battery"),lambda m:self.volts(m.data/1000),qos_profile_sensor_data)
        self.node.create_subscription(String,"/spade/safety_state",self.safety,10)
        self.node.create_subscription(String,"/spade/ack",self.on_ack,10)
        self.node.create_subscription(String,"/spade/room",self.room,10)
        self.node.create_subscription(UInt8,"voice_command",lambda m:self.edge.on_voice(m.data),10)

    def pose(self,msg):
        p=msg.pose.pose.position;frame=msg.header.frame_id
        if not all(math.isfinite(n) for n in [p.x,p.y]):return
        last=self.edge.last_pose
        if last and last[2]==frame:
            step=math.hypot(last[0]-p.x,last[1]-p.y)
            if step<2:self.edge.trail_distance+=step
        self.edge.last_pose=(p.x,p.y,frame)
        pose={"x":p.x,"y":p.y,"theta":yaw(msg.pose.pose.orientation),"frame":frame}
        if self.tf and msg.child_frame_id:
            try:
                at=self.ros.time.Time.from_msg(msg.header.stamp)
                try:tf=self.tf.lookup_transform("map",msg.child_frame_id,at).transform
                except Exception:
                    # The map position often lags the wheels by a few ms: use the newest one, but never one older than 1 s.
                    got=self.tf.lookup_transform("map",msg.child_frame_id,self.ros.time.Time())
                    if abs((at-self.ros.time.Time.from_msg(got.header.stamp)).nanoseconds)>1e9:raise
                    tf=got.transform
                pose=dict(x=tf.translation.x,y=tf.translation.y,theta=yaw(tf.rotation),frame="map")
            except Exception: pass
        self.edge.put("velocity",msg.twist.twist.linear.x)
        self.edge.put("pose",pose);self.edge.put("distance",round(self.edge.trail_distance,2))

    def nav_plan(self,msg):
        if self.active_nav or (self.edge.get("safety") or {}).get("exploring") is True:
            last = getattr(self, "last_body_path", 0)
            if time.monotonic()-last > 1: self.route(msg, native=True)

    def route(self,msg,native=False):
        if not native: self.last_body_path = time.monotonic()
        points = []
        if msg.header.frame_id == "map" and 2 <= len(msg.poses) <= 2048:
            for ps in msg.poses:
                p = ps.pose.position
                if ps.header.frame_id not in ("","map") or not all(math.isfinite(v) for v in (p.x,p.y)):
                    points = []
                    break
                points.append([round(p.x,3),round(p.y,3)])
        if native and points:
            pose = self.edge.get("pose") or {}
            if pose.get("frame") == "map":
                i = min(range(len(points)),key=lambda k: math.dist(points[k],(pose["x"],pose["y"])))
                points = points[i:]
        self.edge.put("route",points)

    def map_update(self,msg):
        self.grid=msg;self.last_grid=time.monotonic()

    def nav_ready(self):
        return bool(self.nav and self.nav.server_is_ready())

    def cancel_nav(self):
        self.edge.put("route",[])
        mission=self.active_nav;self.active_nav=None
        self.edge.fields.pop("goalDistance",None);self.edge.fields.pop("eta",None)
        if mission:
            if mission.get("handle"): mission["handle"].cancel_goal_async()
            self.edge.ack(mission["id"],"rejected","Navigation cancelled")

    def navigate(self,id_,point,action):
        pose=self.edge.get("pose")
        if self.active_nav or not point or not pose or point.get("frame")!="map" or pose["frame"]!="map" or not all(isinstance(point.get(k), (int,float)) and math.isfinite(point[k]) for k in ("x","y","theta")):
            self.edge.roam=None;self.edge.ack(id_,"rejected","A free navigator and a localized map goal are required");return
        goal=self.goal_type.Goal();goal.pose.header.frame_id="map";goal.pose.header.stamp=self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(point["x"]);goal.pose.pose.position.y=float(point["y"])
        goal.pose.pose.orientation.z=math.sin(point["theta"]/2);goal.pose.pose.orientation.w=math.cos(point["theta"]/2)
        mission={"id":id_,"at":time.monotonic()};self.active_nav=mission
        def accepted(future):
            try:
                handle=future.result()
                if self.active_nav is not mission:
                    if handle.accepted: handle.cancel_goal_async()
                    return
                if not handle.accepted: raise ValueError("Nav2 rejected the goal")
                mission["handle"]=handle
                self.edge.ack(id_,"accepted",action+" · Nav2 goal accepted")
                handle.get_result_async().add_done_callback(finished)
            except Exception:
                if self.active_nav is mission:self.active_nav=None;self.edge.roam=None;self.edge.ack(id_,"rejected","Nav2 rejected the goal")
        def finished(future):
            if self.active_nav is not mission:return
            self.active_nav=None
            self.edge.put("route",[])
            self.edge.fields.pop("goalDistance",None);self.edge.fields.pop("eta",None)
            try:ok=future.result().status==4
            except Exception:ok=False
            if ok and action=="frontier roam" and self.edge.roam:self.edge.next_frontier()
            else:
                self.edge.roam=None;self.edge.ack(id_,"completed" if ok else "rejected",("Waypoint reached" if ok else "Navigation ended without arrival")+" · "+action)
        def feedback(info):
            if self.active_nav is not mission:return
            value=info.feedback
            distance=value.distance_remaining
            eta=value.estimated_time_remaining.sec+value.estimated_time_remaining.nanosec/1e9
            if math.isfinite(distance) and distance>=0:self.edge.put("goalDistance",distance)
            if math.isfinite(eta) and eta>=0:self.edge.put("eta",eta)
        self.nav.send_goal_async(goal,feedback_callback=feedback).add_done_callback(accepted)

    def scan(self,msg):
        values=(r for r in msg.ranges if math.isfinite(r) and msg.range_min<=r<=msg.range_max)
        self.edge.put("obstacle",min(values,default=None))
        if self.tf:
            try:
                target=(self.edge.get("pose") or {}).get("frame","odom")
                tf=self.tf.lookup_transform(target,msg.header.frame_id,self.ros.time.Time.from_msg(msg.header.stamp)).transform
                pts=[];heading=yaw(tf.rotation)
                for i in range(0,len(msg.ranges),max(1,len(msg.ranges)//80)):
                    r=msg.ranges[i]
                    if math.isfinite(r) and msg.range_min<=r<=min(8,msg.range_max):
                        a=heading+msg.angle_min+i*msg.angle_increment
                        pts.append(dict(x=tf.translation.x+r*math.cos(a),y=tf.translation.y+r*math.sin(a),kind="obstacle",frame=target))
                self.edge.put("returns",pts)
            except Exception: pass
    def battery(self,msg):
        if math.isfinite(msg.percentage) and 0<=msg.percentage<=1:self.edge.put("battery",round(100*msg.percentage))
        elif math.isfinite(msg.voltage) and msg.voltage>0:self.volts(msg.voltage)
    def volts(self,v):
        if 0<v<60:self.edge.put("batteryVolts",round(v,2))
        pct=battery_percent(v)
        if pct is not None:self.edge.put("battery",pct)
    def read(self,msg):
        try:
            v=json.loads(msg.data)
            return v if isinstance(v,dict) else {}
        except (TypeError,ValueError):return {}
    def safety(self,msg):self.edge.put("safety",self.read(msg))
    def room(self,msg):
        for k,v in self.read(msg).items():
            if k in ["zone","door","lux","humidity","motion","goalDistance","eta"]:self.edge.put(k,v)
    def on_ack(self,msg):
        a=self.read(msg);id_=a.get("id")
        if self.edge.pending.get(id_,0)<time.monotonic() or a.get("state") not in ["completed","rejected","accepted"]:return
        if a["state"]=="accepted":self.edge.pending[id_]=time.monotonic()+600
        self.edge.ack(id_,a["state"],a.get("detail","Hardware supervisor acknowledgement"))
        if a["state"]!="accepted":self.edge.pending.pop(id_,None)
    def send(self,j):
        msg=self.String();msg.data=json.dumps(j);self.pub.publish(msg)
    def spin(self):
        self.ros.spin_once(self.node,timeout_sec=0)
        now=time.monotonic()
        safety=self.edge.get("safety") or {}
        if self.active_nav and (self.edge.inhibited or not safety.get("armed") or "navigate waypoint" not in safety.get("capabilities",[]) or now-self.edge.last_link>5 or now-self.active_nav["at"]>180):
            self.edge.roam=None;self.cancel_nav()
        if self.grid is not None and now-self.last_plan>=2 and now-self.last_grid<30:
            self.last_plan=now
            self.edge.put("frontiers",frontier_goals(self.grid,self.edge.get("pose")))

def run(use_ros):
    config=json.loads(CONFIG.read_text());edge=Edge(use_ros);edge.config=config;next_report=0;live_camera=False
    try:
        while True:
            if edge.transport:
                for _ in range(12):edge.transport.spin()
            now=time.monotonic()
            edge.pending={k:v for k,v in edge.pending.items() if v>=now}
            if now-edge.last_link>5 and not edge.inhibited:edge.inhibit()
            if now>=next_report:
                next_report=now+1.0
                if now-edge.cam_at>2:edge.camera();edge.cam_at=now
                grid=getattr(edge.transport,"grid",None) if edge.transport else None
                if grid is not None and edge.transport.last_grid>edge.map_sent and now-edge.map_sent>5:
                    edge.map_sent=now
                    info=grid.info
                    picture=encode_grid(info.width,info.height,grid.data,info.resolution,info.origin.position.x,info.origin.position.y)
                    if picture:
                        try:post(config["url"],"map-push",picture,config["token"])
                        except (OSError,ValueError):edge.map_sent=0.0
                pumping=edge.pump is not None and edge.pump.is_alive()
                if live_camera and edge.get("camera") and edge.frame is None and not pumping:
                    edge.frame=edge.camera(capture=True)
                ack=edge.confirmations[0] if edge.confirmations else None
                try:
                    sent=time.monotonic()
                    reply=post(config["url"],"report",{"telemetry":edge.snapshot(),"overrideObserved":edge.epoch or 0,"ack":ack,"frame":edge.frame},config["token"])
                    edge.put("latency",round((time.monotonic()-sent)*1000))
                    if ack:edge.confirmations.popleft()
                    edge.frame=None;edge.reply(reply);live_camera=reply.get("cameraLive") is True;edge.watch(live_camera)
                except (OSError,ValueError) as err:
                    live_camera=False;edge.frame=None
                    print("Hub unavailable:", type(err).__name__,flush=True)
            time.sleep(.05)
    finally:edge.inhibit()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);subs=p.add_subparsers(dest="action",required=True)
    sub=subs.add_parser("pair");sub.add_argument("url")
    sub=subs.add_parser("run");sub.add_argument("--ros",action="store_true")
    args=p.parse_args()
    if args.action=="pair":pair(args.url)
    else:run(args.ros)
