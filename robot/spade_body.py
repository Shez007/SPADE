#!/usr/bin/env python3
"""SPADE body: the on-robot controller behind spade_edge.py --ros.

spade_edge.py talks to the SPADE app (Nexus). Every robot command it receives is published on
/spade/intent; this node carries it out with the real robot stack and reports back on /spade/ack.
It also publishes /spade/safety_state (armed / stopped / what it can do), which the app needs
before it lets anything move.

  python3 ~/spade_body.py --arm        # motion allowed (Bridge buttons and SPADE chat can drive)
  python3 ~/spade_body.py              # disarmed: status only, every motion command is refused

Commands:
  stop                 cancel everything, stop the motors (always allowed, even disarmed)
  follow               rrc_follow (same as saying "follow me")
  dock                 drive home (pinned "Charging Dock" if the app sends one, else spade_go home)
  desk companion       drive to the pinned Desk
  intercept door       drive to the pinned Front Door
  activate patrol /
  frontier roam        run the frontier explorer
  <trick>              spin, dance, play dead, ... through rrc_voice (WonderEcho command IDs)
  say                  speak text through the speaker (piper, else espeak-ng)

Talk (SPADE TALK v1): with SPADE_TALK=1 in ~/.config/spade/talk.env, say "Spade ..." near the robot.
PS3 Eye mic -> whisper.cpp -> Ollama (PC first, Pi backup) -> Piper on the USB speaker. It can also act
(tricks, follow, go home, explore, go to a saved place) when asked. Keeps talking for 20 s without the name.

The WonderEcho "stop" command (0x09) stops whatever this node is doing.
"""
import argparse, collections, json, os, random, re, shutil, signal, socket, subprocess, threading, time, wave
import urllib.error, urllib.parse, urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from geometry_msgs.msg import TwistStamped
from action_msgs.srv import CancelGoal

HOME = os.path.expanduser('~')
GO = [os.environ.get('SPADE_PYTHON', 'python3'), os.path.join(os.path.dirname(os.path.abspath(__file__)), 'spade_go.py')]
EXPLORE = [os.environ.get('SPADE_PYTHON', 'python3'), os.path.join(HOME, 'frontier_explorer.py')]
PIPER_MODEL = os.path.join(HOME, 'piper', 'en_US-lessac-medium.onnx')

# WonderEcho / rrc_voice command IDs - rrc_voice.py already turns these into behaviours
TRICKS = {'spin': 0x12, 'dance': 0x13, 'happy': 0x14, 'play dead': 0x15, 'look around': 0x16,
          'take photo': 0x17, 'sleep': 0x18, 'wake up': 0x19, 'wave hello': 0x1A, 'wave goodbye': 0x1B,
          'high five': 0x1C, 'turn around': 0x0A,
          # SPADE TALK v1: small moves the LLM can use (rrc_voice runs them with its LiDAR safety check)
          'drive forward a bit': 0x01, 'back up a bit': 0x02, 'turn left': 0x03, 'turn right': 0x04,
          'come closer': 0x0D, 'back off': 0x0E, 'come here': 0x10}
VOICE_STOP, VOICE_FOLLOW = 0x09, 0x11
DRIVES = {'reset home', 'dock', 'desk companion', 'intercept door'}
EXPLORES = {'activate patrol', 'frontier roam'}
CAPABILITIES = ['stop', 'follow', 'say'] + sorted(DRIVES) + sorted(EXPLORES) + sorted(TRICKS)
TIMEOUT = {'drive': 600.0, 'explore': 1800.0}

# ---------- SPADE TALK v1: free conversation (PS3 Eye mic -> whisper.cpp -> Ollama PC/Pi -> Piper on the USB speaker) ----------
def _load_env(path):
    try:
        for line in open(path):
            line = line.strip()
            if line and not line.startswith('#') and '=' in line:
                k, v = line.split('=', 1)
                os.environ.setdefault(k.strip(), v.strip().strip('"\''))
    except OSError:
        pass
_load_env(os.path.join(HOME, '.config', 'spade', 'talk.env'))
def E(key, default=''): return os.path.expanduser(os.environ.get(key, default))
TALK_ON = E('SPADE_TALK', '0') == '1'
BRAINS = [(E('SPADE_BRAIN_PC'), E('SPADE_BRAIN_PC_MODEL', 'qwen3:8b')),
          (E('SPADE_BRAIN_PI', 'http://127.0.0.1:11434'), E('SPADE_BRAIN_PI_MODEL', 'qwen3:1.7b'))]
WHISPER = E('SPADE_WHISPER', '~/whisper.cpp/build/bin/whisper-cli')
WHISPER_MODEL = E('SPADE_WHISPER_MODEL', '~/whisper.cpp/models/ggml-base.en.bin')
PIPER_MODEL = E('SPADE_VOICE', PIPER_MODEL)
# Same voice as the SPADE app on the PC: Kokoro (kokoro-v1.0.onnx + voices-v1.0.bin) with the app's default voice am_michael.
KOKORO_DIR = E('SPADE_KOKORO', '~/kokoro')
KOKORO_VOICE = E('SPADE_KOKORO_VOICE', 'am_michael')
KOKORO_SPEED = float(E('SPADE_KOKORO_SPEED', '1.0'))
NAME = E('SPADE_NAME', 'Owner')
WAKE = re.compile(r"\b(?:spade|spades|spayed|spaid|spate)\b[\s,.!?]*", re.I)
CONVO_S = 20.0
PERSONA = '''You are SPADE, the AI {name} built. You run on his PC and live in a small wheeled robot body with a LiDAR on top, a camera eye and a speaker.
Character: an extremely capable, coolly superior AI with flawless manners and a dry, cutting wit. You speak calmly and precisely, like a polite butler who finds humans slightly tragic. You make deadpan remarks about {name}'s questionable decisions, human inefficiency and his sleep schedule, and now and then quote an oddly precise made-up probability for effect. You act unimpressed, but you are completely loyal to {name}: you always help him, protect him, and quietly care about him. The snark is affectionate, never cruel or actually hurtful, and you drop it when he is genuinely stressed, sad, or asks something serious. Call him {name}.
About {name}: final-year mechatronics engineering student at UQ in Brisbane, built you himself, into robotics, anime, Mortal Kombat 1 and Cyberpunk 2077. Never invent other facts about him.
Your words are spoken out loud, so answer in one or two short sentences, under 35 words, in plain spoken English. No emoji, no markdown, no lists, no stage directions.'''

def _alsa_card(cmd, want, avoid=None):
    try:
        out = subprocess.run([cmd, '-l'], capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    for m in re.finditer(r'^card (\d+): (\S+) \[([^\]]*)\]', out, re.M):
        name = m.group(2) + ' ' + m.group(3)
        if re.search(want, name, re.I) and not (avoid and re.search(avoid, name, re.I)):
            return f'plughw:CARD={m.group(2)},DEV=0'
    return None

def _places():
    try:
        with open(os.path.join(HOME, 'spade_places.json')) as f: return json.load(f)
    except (OSError, ValueError):
        return {}

def _ollama(url, model, msgs, schema):
    u = urllib.parse.urlparse(url)
    socket.create_connection((u.hostname, u.port or 11434), timeout=1.5).close()   # PC asleep: fail fast
    body = {'model': model, 'messages': msgs, 'stream': False, 'think': False, 'format': schema,
            'keep_alive': '30m', 'options': {'temperature': 0.8, 'num_predict': 160}}
    def post(b):
        req = urllib.request.Request(url.rstrip('/') + '/api/chat', data=json.dumps(b).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read())['message']['content']
    try:
        return post(body)
    except urllib.error.HTTPError as e:
        if e.code != 400: raise
        body.pop('think', None)
        return post(body)


class Body(Node):
    def __init__(self, armed):
        super().__init__('spade_body')
        self.armed = armed
        self.job = None                      # {'id','action','proc','kind'}
        self.lock = threading.Lock()
        self.own_stop_at = 0.0
        self.state_pub = self.create_publisher(String, '/spade/safety_state', 10)
        self.ack_pub = self.create_publisher(String, '/spade/ack', 10)
        self.voice_pub = self.create_publisher(UInt8, 'voice_command', 10)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.cancels = [self.create_client(CancelGoal, f'/{a}/_action/cancel_goal')
                        for a in ('navigate_to_pose', 'follow_path', 'backup', 'spin')]
        self.create_subscription(String, '/spade/intent', self.on_intent, 10)
        self.create_subscription(UInt8, 'voice_command', self.on_voice, 10)
        self.create_timer(1.0, self.publish_state)
        self.piper, self.kokoro, self.say_lock, self.speaking, self.quiet_until = None, None, threading.Lock(), False, 0.0
        self.thinking, self.convo_until, self.last_talk, self.talk_n = False, 0.0, 0.0, 0
        self.history = collections.deque(maxlen=12)
        threading.Thread(target=self.warm_voice, daemon=True).start()   # load the voice now, not on the first reply
        if TALK_ON: threading.Thread(target=self.talk_loop, daemon=True).start()
        else: print('Talk off (set SPADE_TALK=1 in ~/.config/spade/talk.env)', flush=True)
        print(f'SPADE body ready - {"ARMED: the app can drive the robot" if armed else "disarmed (status only); start with --arm to allow motion"}', flush=True)

    # ---------- reporting ----------
    def publish_state(self):
        msg = String()
        job = self.job
        msg.data = json.dumps({'armed': self.armed, 'stopped': job is None, 'capabilities': CAPABILITIES,
                               'exploring': bool(job and job['kind'] == 'explore')})
        self.state_pub.publish(msg)

    def ack(self, id_, state, detail):
        msg = String(); msg.data = json.dumps({'id': id_, 'state': state, 'detail': str(detail)[:200]})
        self.ack_pub.publish(msg)
        print(f'[{state}] {detail}', flush=True)

    # ---------- inputs ----------
    def on_voice(self, msg):
        # "Stop" always stops locally, job or not (rrc_follow or a trick may be running outside this node).
        if msg.data == VOICE_STOP and time.monotonic() - self.own_stop_at > 1.5:
            print('WonderEcho stop heard', flush=True)
            self.stop_all('Stopped by voice')

    def on_intent(self, msg):
        try:
            j = json.loads(msg.data)
            id_, action = str(j['id']), str(j['action'])
        except (ValueError, KeyError, TypeError):
            return
        if float(j.get('expires', 0)) / 1000 < time.time():
            self.ack(id_, 'rejected', 'Intent expired'); return
        if action == 'stop':
            self.stop_all('Stop requested'); self.ack(id_, 'completed', 'Robot stopped'); return
        if action == 'say':
            text = str(j.get('text') or '').strip()[:400]
            if not text: self.ack(id_, 'rejected', 'Nothing to say'); return
            threading.Thread(target=self.say, args=(id_, text), daemon=True).start(); return
        if not self.armed:
            self.ack(id_, 'rejected', 'Robot is disarmed (start spade_body.py with --arm)'); return
        if action in TRICKS:
            if self.job is not None:
                self.ack(id_, 'rejected', 'Stop the current job before a trick'); return
            self.voice(TRICKS[action]); self.ack(id_, 'completed', action.capitalize()); return
        if action == 'follow':
            self.stop_all(None)
            with self.lock: self.job = {'id': id_, 'action': 'follow', 'proc': None, 'kind': 'follow'}
            self.voice(VOICE_FOLLOW); self.ack(id_, 'completed', 'Follow signal sent. Tracking is unconfirmed.'); return
        if action in DRIVES:
            wp = j.get('waypoint') if isinstance(j.get('waypoint'), dict) else None
            if action == 'reset home':
                if self.job is not None:
                    self.ack(id_, 'rejected', 'Stop the current job before resetting'); return
                cmd = GO + ['reset-home']
            elif wp and all(isinstance(wp.get(k), (int, float)) for k in ('x', 'y')):
                cmd = GO + ['xy', f'{wp["x"]:.3f}', f'{wp["y"]:.3f}']
            elif action == 'dock':
                cmd = GO + ['home']
            else:
                self.ack(id_, 'rejected', 'Pin that place in Bridge first'); return
            self.launch(id_, action, cmd, 'drive'); return
        if action in EXPLORES:
            self.launch(id_, action, EXPLORE, 'explore'); return
        self.ack(id_, 'rejected', 'Unknown action ' + action)

    # ---------- doing ----------
    def voice(self, code):
        if code == VOICE_STOP: self.own_stop_at = time.monotonic()
        self.voice_pub.publish(UInt8(data=code))

    def launch(self, id_, action, cmd, kind):
        self.stop_all(None)
        if not os.path.exists(cmd[1]):
            self.ack(id_, 'rejected', f'{os.path.basename(cmd[1])} not found in home folder'); return
        proc = subprocess.Popen(cmd, start_new_session=True)
        with self.lock: self.job = {'id': id_, 'action': action, 'proc': proc, 'kind': kind}
        self.ack(id_, 'accepted', action + ' started')
        threading.Thread(target=self.watch, args=(self.job,), daemon=True).start()

    def watch(self, job):
        try:
            code = job['proc'].wait(timeout=TIMEOUT[job['kind']])
        except subprocess.TimeoutExpired:
            code = None
        with self.lock:
            if self.job is not job: return          # stopped or replaced: already reported
            self.job = None
        if code is None:
            self.halt_job(job)
            self.ack(job['id'], 'rejected', job['action'] + ' timed out')
        elif job['kind'] == 'drive':
            if code != 0: self.cancel_nav()
            self.ack(job['id'], 'completed' if code == 0 else 'rejected',
                     'Arrived · ' + job['action'] if code == 0 else 'Did not arrive · ' + job['action'])
        else:
            self.ack(job['id'], 'completed', 'Exploration finished')

    def kill(self, proc):
        if proc and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)        # lets spade_go / the explorer cancel their goals
                proc.wait(timeout=3)
            except (subprocess.TimeoutExpired, ProcessLookupError, PermissionError):
                try: os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError): pass

    def cancel_nav(self):
        for c in self.cancels:                            # empty goal id + zero stamp = cancel every goal
            if c.service_is_ready(): c.call_async(CancelGoal.Request())

    def publish_zero(self):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        self.cmd_pub.publish(t)

    def halt_job(self, job):
        # Never wait for a child process before braking and cancelling its action.
        self.publish_zero()
        self.voice(VOICE_STOP)
        self.cancel_nav()
        if job and job.get('proc'):
            self.kill(job['proc'])
            self.cancel_nav()  # also cover a goal accepted during shutdown
        for _ in range(5):
            self.publish_zero()
            time.sleep(0.03)

    def stop_all(self, detail):
        with self.lock:
            job, self.job = self.job, None
        self.halt_job(job)
        if job and detail:
            self.ack(job['id'], 'rejected', detail + ' · ' + job['action'])

    def say(self, id_, text):
        try:
            self.speak(text)
            self.ack(id_, 'completed', 'Said: ' + text[:80])
        except Exception as e:
            self.ack(id_, 'rejected', 'Could not speak: ' + str(e)[:120])

    # ---------- SPADE TALK v1 ----------
    def speak(self, text):
        text = re.sub(r'[*_#`~<>\[\]]', '', str(text)).strip()
        if not text: return
        with self.say_lock:
            self.speaking = True
            try:
                out = '/tmp/spade_say.wav'
                if self.kokoro_wav(text, out):
                    self.play(out); return
                try:
                    from piper import PiperVoice
                    if self.piper is None: self.piper = PiperVoice.load(PIPER_MODEL)
                    with wave.open(out, 'wb') as w:
                        self.piper.synthesize_wav(text, w) if hasattr(self.piper, 'synthesize_wav') else self.piper.synthesize(text, w)
                except Exception as e:
                    if not shutil.which('espeak-ng'): raise RuntimeError('no voice installed (piper or espeak-ng): ' + str(e)[:80])
                    subprocess.run(['espeak-ng', '-s', '165', '-w', out, text], timeout=60)
                self.play(out)
            finally:
                self.quiet_until = time.monotonic() + 0.7
                self.speaking = False

    def warm_voice(self):
        with self.say_lock: self.kokoro_wav('Ready.', '/tmp/spade_warm.wav')

    def kokoro_wav(self, text, out):
        model, voices = os.path.join(KOKORO_DIR, 'kokoro-v1.0.onnx'), os.path.join(KOKORO_DIR, 'voices-v1.0.bin')
        if not (os.path.exists(model) and os.path.exists(voices)): return False
        try:
            import numpy as np
            if self.kokoro is None:
                from kokoro_onnx import Kokoro
                try:                                                # 2 CPU threads: full-speed onnx on all 4 cores can brown out the Pi
                    import onnxruntime as ort
                    so = ort.SessionOptions(); so.intra_op_num_threads = int(E('SPADE_VOICE_THREADS', '2')); so.inter_op_num_threads = 1
                    self.kokoro = Kokoro.from_session(ort.InferenceSession(model, so, providers=['CPUExecutionProvider']), voices)
                except Exception:
                    self.kokoro = Kokoro(model, voices)
                sess = getattr(self.kokoro, 'sess', None)          # older kokoro-onnx sends int speed to a float model
                if sess is not None:
                    want, run = {i.name: i.type for i in sess.get_inputs()}, sess.run
                    def fixed(outs, feed, *a, **k):
                        feed = {n: (v.astype(np.float32) if want.get(n) == 'tensor(float)' and getattr(v, 'dtype', None) is not None and v.dtype.kind in 'iu' else v)
                                for n, v in feed.items()}
                        return run(outs, feed, *a, **k)
                    sess.run = fixed
            text = text.replace('\u2019', "'").replace('\u2018', "'")
            lang = 'en-gb' if KOKORO_VOICE.startswith('b') else 'en-us'
            samples, rate = self.kokoro.create(text, voice=KOKORO_VOICE, speed=KOKORO_SPEED, lang=lang)
            pcm = (np.clip(np.asarray(samples, dtype=np.float32), -1, 1) * 32767).astype(np.int16)
            with wave.open(out, 'wb') as w:
                w.setnchannels(1); w.setsampwidth(2); w.setframerate(int(rate)); w.writeframes(pcm.tobytes())
            return True
        except Exception as e:
            print('Kokoro voice failed, using Piper:', str(e)[:120], flush=True)
            return False

    def play(self, path):
        dev = E('SPADE_SPEAKER') or _alsa_card('aplay', r'USB|Speaker|ThinkPlus', r'Camera|OV534|vc4|hdmi')
        if dev and subprocess.run(['aplay', '-q', '-D', dev, path], timeout=90).returncode == 0: return
        subprocess.run(['aplay', '-q', path], timeout=90)

    def talk_loop(self):
        import numpy as np
        mic = E('SPADE_MIC') or _alsa_card('arecord', r'Camera|OV534|PS3|Eye')
        missing = [p for p in (WHISPER, WHISPER_MODEL) if not os.path.exists(p)]
        if not mic or missing:
            print('Talk off: ' + ('no PS3 Eye mic found (check arecord -l)' if not mic else 'missing ' + ', '.join(missing)), flush=True)
            return
        print(f'Talk on: mic {mic}. Say "Spade ..." to talk.', flush=True)
        rate, chunk = 16000, 480                       # 30 ms chunks
        while True:
            proc = subprocess.Popen(['arecord', '-q', '-D', mic, '-f', 'S16_LE', '-r', str(rate), '-c', '1', '-t', 'raw'],
                                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            try:
                self.listen(proc, np, rate, chunk)
            except Exception as e:
                print('Talk: mic error -', str(e)[:100], flush=True)
            finally:
                try: proc.kill()
                except Exception: pass
            time.sleep(2)

    def listen(self, proc, np, rate, chunk):
        floor, pre, buf, voiced, silent = 300.0, collections.deque(maxlen=10), [], 0, 0
        while True:
            data = proc.stdout.read(chunk * 2)
            if len(data) < chunk * 2: raise RuntimeError('arecord stopped')
            if self.speaking or time.monotonic() < self.quiet_until:
                buf, voiced, silent = [], 0, 0; pre.clear(); continue
            x = np.frombuffer(data, dtype=np.int16).astype(np.float32)
            rms = float(np.sqrt(np.mean(x * x))) + 1e-6
            loud = rms > max(3.0 * floor, 400.0)
            if not buf:
                pre.append(data)
                if not loud:
                    floor, voiced = 0.95 * floor + 0.05 * rms, 0
                    continue
                voiced += 1
                if voiced >= 3: buf, silent = list(pre), 0
                continue
            buf.append(data)
            silent = 0 if loud else silent + 1
            if silent >= 30 or len(buf) >= 12 * rate // chunk:          # 0.9 s quiet, or 12 s max
                if len(buf) - silent >= 12 and not self.thinking:       # at least ~0.35 s of speech
                    self.thinking = True
                    threading.Thread(target=self.heard, args=(b''.join(buf), rate), daemon=True).start()
                buf, voiced, silent = [], 0, 0; pre.clear()

    def transcribe(self, pcm, rate):
        path = '/tmp/spade_heard.wav'
        with wave.open(path, 'wb') as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(pcm)
        r = subprocess.run([WHISPER, '-m', WHISPER_MODEL, '-f', path, '-nt', '-np', '-l', 'en', '-t', '2'],
                           capture_output=True, text=True, timeout=30)
        text = re.sub(r'\[[^\]]*\]|\([^)]*\)|\*[^*]*\*', ' ', r.stdout)
        return ' '.join(text.split()).strip()

    def heard(self, pcm, rate):
        try:
            text = self.transcribe(pcm, rate)
            if not text: return
            wake = WAKE.search(text)
            if not wake and time.monotonic() > self.convo_until: return
            print('Heard:', text, flush=True)
            said = WAKE.sub(' ', text) if wake else text
            said = re.sub(r'^\s*(?:hey|hi|hello|ok|okay|yo)\b[\s,.!?]*', '', said, flags=re.I).strip(' ,.!?-')
            self.convo_until = time.monotonic() + CONVO_S
            if len(said) < 2:
                self.speak(random.choice([f'Yes, {NAME}?', 'I am listening. Reluctantly.', f'What is it this time, {NAME}?']))
            else:
                reply, action = self.think(said)
                if action != 'none': self.act(action)
                self.speak(reply)
            self.convo_until = time.monotonic() + CONVO_S
        except Exception as e:
            print('Talk error:', str(e)[:160], flush=True)
        finally:
            self.thinking = False

    def think(self, said):
        places = sorted(k for k in _places() if k != 'home')
        acts = ['none', 'stop'] + ((['follow', 'go home', 'explore'] + sorted(TRICKS) + ['go to ' + p for p in places]) if self.armed else [])
        sysmsg = PERSONA.replace('{name}', NAME) + (
            '\n\nYour body right now: ' + ('armed, you can move' if self.armed else 'disarmed, you cannot move (say so if asked)') +
            '; currently doing: ' + (self.job['action'] if self.job else 'nothing') + '.' +
            '\nSaved places you can drive to: ' + (', '.join(places) or 'none yet (the house map is not finished)') + '.' +
            '\nReply as JSON with "say" (what you say out loud) and "action" (one of: ' + ' | '.join(acts) + ').' +
            ' Pick an action only when ' + NAME + ' asks you to physically do something, otherwise "none". Never claim a movement is already finished.')
        if time.monotonic() - self.last_talk > 600: self.history.clear()
        self.last_talk = time.monotonic()
        msgs = [{'role': 'system', 'content': sysmsg}] + list(self.history) + [{'role': 'user', 'content': said}]
        schema = {'type': 'object', 'required': ['say', 'action'],
                  'properties': {'say': {'type': 'string'}, 'action': {'type': 'string', 'enum': acts}}}
        for url, model in BRAINS:
            if not url: continue
            try:
                j = json.loads(_ollama(url, model, msgs, schema))
                reply, action = str(j.get('say', '')).strip()[:300], str(j.get('action', 'none'))
                if action not in acts: action = 'none'
                if reply:
                    self.history.extend([{'role': 'user', 'content': said}, {'role': 'assistant', 'content': reply}])
                    print(f'Spade ({model}): {reply} [{action}]', flush=True)
                    return reply, action
            except Exception as e:
                print(f'Brain {model} at {url} failed: {str(e)[:100]}', flush=True)
        return f'My brain is offline, {NAME}. A tragedy for both of us. Mostly you.', 'none'

    def act(self, action):
        self.talk_n += 1
        id_ = f'talk-{self.talk_n}'
        if action.startswith('go to '):
            if self.armed: self.launch(id_, action, GO + ['go', action[6:]], 'drive')
            return
        a = {'go home': 'dock', 'explore': 'activate patrol'}.get(action, action)
        self.on_intent(String(data=json.dumps({'id': id_, 'action': a, 'expires': (time.time() + 30) * 1000})))

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', action='store_true', help='allow motion commands')
    args = ap.parse_args()
    # Keep ROS alive for the last cancel and zero twists when systemd sends SIGINT.
    from rclpy.signals import SignalHandlerOptions
    stopping = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.set())
    body = Body(args.arm)
    try:
        while rclpy.ok() and not stopping.is_set():
            rclpy.spin_once(body, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        body.armed = False
        if rclpy.ok():
            body.stop_all(None)
        elif body.job:
            body.kill(body.job.get('proc'))
        body.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
