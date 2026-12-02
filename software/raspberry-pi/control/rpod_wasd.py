#!/usr/bin/env python3
"""Local-only browser teleoperation for the existing RPOD WHEEL PI BENCH Nano.
Run on Pi; tunnel TCP 8010 over SSH. No camera or firmware changes required.
"""
import argparse
import json
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PULSE_MS = 300
LEASE = 0.35
TOKEN = secrets.token_hex(24)
LOCK = threading.Lock()
STATE = dict(seq=-1, armed=False, keys='', seen=0.0, status='Starting', rpm=[0,0], ready=False)


def wheels(keys):
    keys = set(keys)
    if 's' in keys or ('a' in keys and 'd' in keys):
        return (0, 0)
    if 'w' in keys:
        return (10, 20) if 'a' in keys else (20, 10) if 'd' in keys else (15, 15)
    return (0, 15) if 'a' in keys else (15, 0) if 'd' in keys else (0, 0)


HTML = r'''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>RPOD Teleoperation</title>
<style>body{background:#101821;color:#e8eef5;font:16px system-ui;max-width:650px;margin:35px auto;padding:0 18px}h1{margin-bottom:4px}p{color:#b6c5d6}button{font:inherit;cursor:pointer;border:1px solid #56677b;border-radius:10px;padding:12px 16px;background:#203043;color:#fff}button:disabled{opacity:.45;cursor:default}.keys{display:grid;grid-template-columns:repeat(3,90px);gap:9px;justify-content:center;margin:26px 0}.key{border:1px solid #526277;border-radius:10px;text-align:center;padding:15px 2px;background:#182535;font-size:24px}.key small{display:block;font-size:11px;color:#a8b8cb}.key.on{background:#156952;border-color:#7ce2ba}.stop{background:#8a2730;width:100%;font-weight:bold}.panel{border:1px solid #425267;border-radius:12px;padding:16px;margin:18px 0}.row{display:flex;justify-content:space-between;gap:10px;align-items:center}.big{font-size:27px;font-weight:bold;font-variant-numeric:tabular-nums}#status{font-weight:bold}#note{min-height:24px}code{color:#b1c7dc}</style>
<h1>RPOD | Manual drive</h1><p>Hold WASD. Release to stop. Forward-only wheel PI control.</p>
<div class="panel"><div class="row"><span id="status">Connecting…</span><button id="arm" disabled>Enable driving</button></div><p id="note">Keep motor power OFF until ready.</p><div class="row"><div>Left target<div class="big" id="left">0 RPM</div></div><div>Right target<div class="big" id="right">0 RPM</div></div></div><p>Last measured wheel speeds: <span id="measured">—</span></p></div>
<div class="keys"><div></div><div class="key" id="kw">W<small>Forward</small></div><div></div><div class="key" id="ka">A<small>Left</small></div><div class="key" id="ks">S<small>Stop</small></div><div class="key" id="kd">D<small>Right</small></div></div>
<button class="stop" id="stop">STOP / DISARM (Space or Esc)</button><p>W + A / W + D: curved forward motion. Losing window focus or connection disarms the controller. Keep the physical power switch within reach.</p>
<script>
const token = '__TOKEN__'; const keys = new Set(); let seq = Date.now()*1000, armed = false, ready = false, newest = -1, lastReply = performance.now(), inflight = 0;
const $ = id => document.getElementById(id);
function show(){for(const k of 'wasd') $('k'+k).classList.toggle('on',keys.has(k)); $('arm').disabled=!ready||armed; $('arm').textContent=armed?'Driving enabled':'Enable driving';}
function stop(reason){armed=false; keys.clear(); $('note').textContent=reason; show();}
async function send(action='tick'){
 if(action==='tick' && inflight>=2)return;
 const n=++seq; const body=JSON.stringify({token,seq:n,action,keys:[...keys].join(''),armed}); inflight++;
 try{const r=await fetch('/command',{method:'POST',headers:{'Content-Type':'application/json'},body,cache:'no-store',keepalive:action==='stop'}); if(!r.ok)throw Error('HTTP '+r.status); const d=await r.json(); if(n<newest)return; newest=n; lastReply=performance.now(); ready=d.ready; if(armed && !d.armed && n===seq){stop('Disarmed. Enable driving again.');} $('status').textContent=d.status; $('left').textContent=d.target[0]+' RPM'; $('right').textContent=d.target[1]+' RPM'; $('measured').textContent=d.rpm.map(x=>x.toFixed(1)).join(' / ')+' RPM'; show();}
 catch(e){if(n>=newest){ready=false;stop('Connection lost. Turn motor power OFF.');$('status').textContent='Disconnected';}}
 finally{inflight--;}
}
function disarm(reason){stop(reason);send('stop');}
$('arm').onclick=()=>{if(!ready)return; keys.clear();armed=true;$('note').textContent='Enabled. Hold WASD to move.'; show(); send('arm');};
$('stop').onclick=()=>disarm('Stopped. Enable driving to resume.');
window.addEventListener('keydown',e=>{const k=e.key.toLowerCase(); if(k===' '||k==='escape'){e.preventDefault();disarm('Emergency stop requested.');return;}if(!'wasd'.includes(k)||k.length!==1)return;e.preventDefault();if(armed&&!e.repeat){keys.add(k);show();send('tick');}});
window.addEventListener('keyup',e=>{const k=e.key.toLowerCase();if(keys.delete(k)){e.preventDefault();show();send('tick');}});
window.addEventListener('blur',()=>disarm('Window lost focus. Disarmed.'));
document.addEventListener('visibilitychange',()=>{if(document.hidden)disarm('Page hidden. Disarmed.');});
window.addEventListener('pagehide',()=>{stop('Page closed.');send('stop');});
setInterval(()=>{if(performance.now()-lastReply>700){ready=false;stop('No heartbeat. Turn motor power OFF.');$('status').textContent='Disconnected';}send();},80);show();send();
</script></html>'''


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, payload, kind='application/json', code=200):
        body = payload.encode() if isinstance(payload, str) else json.dumps(payload).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        if self.path == '/':
            self.reply(HTML.replace('__TOKEN__', TOKEN), 'text/html; charset=utf-8')
        else:
            self.reply({}, code=404)

    def do_POST(self):
        try:
            if self.path != '/command':
                raise ValueError()
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size < 1024:
                raise ValueError()
            d = json.loads(self.rfile.read(size))
            if d.get('token') != TOKEN or type(d.get('seq')) is not int:
                raise ValueError()
            action, keys = d['action'], d['keys']
            if action not in ('tick','arm','stop') or not isinstance(keys,str) or any(k not in 'wasd' for k in keys):
                raise ValueError()
        except (ValueError, KeyError, TypeError, AttributeError):
            self.reply({}, code=400)
            return
        with LOCK:
            if d['seq'] > STATE['seq']:
                STATE['seq'] = d['seq']
                STATE['seen'] = time.monotonic()
                if action == 'stop' or not d.get('armed'):
                    STATE.update(armed=False, keys='')
                elif action == 'arm' and STATE['ready']:
                    STATE.update(armed=True, keys='')
                elif STATE['armed']:
                    STATE['keys'] = keys
            target = wheels(STATE['keys']) if STATE['armed'] else (0,0)
            out = dict(ready=STATE['ready'], armed=STATE['armed'], status=STATE['status'], target=target, rpm=STATE['rpm'])
        self.reply(out)


class Driver:
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()
        self.phase = 'idle'
        self.command = (0,0)
        self.deadline = 0.0
        self.counts = [0,0]

    def write(self, command):
        self.port.write((command+'\n').encode('ascii'))

    def lines(self):
        self.buffer.extend(self.port.read(self.port.in_waiting or 1))
        if len(self.buffer)>8192:
            raise RuntimeError('Serial input overflow')
        while b'\n' in self.buffer:
            line, _, rest = self.buffer.partition(b'\n')
            self.buffer = bytearray(rest)
            yield line.decode(errors='replace').strip()

    def wait_line(self, text, seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            for line in self.lines():
                if line == text:
                    return
            time.sleep(.01)
        raise RuntimeError('Expected Arduino response: '+text)

    def step(self, desired, now):
        for line in self.lines():
            if line.startswith(('FAULT','ERROR','BUSY')) or line=='RPOD WHEEL PI BENCH READY':
                raise RuntimeError('Arduino: '+line)
            if line.startswith('DATA,'):
                fields=line.split(',')
                if len(fields)==12:
                    if self.phase=='active':
                        self.counts[0]+=int(fields[6])
                        self.counts[1]+=int(fields[7])
                    with LOCK:
                        STATE['rpm']=[float(fields[8]),float(fields[9])]
            if line=='DONE STOPPED' and self.phase=='active':
                if any(target>0 and count<=0 for target,count in zip(self.command,self.counts)):
                    raise RuntimeError('No forward encoder motion during pulse')
                self.phase='idle'
            if line=='STOPPED':
                self.phase='idle'
        if self.phase!='idle' and now>self.deadline:
            raise RuntimeError('Arduino response timeout')
        if self.phase=='active' and desired!=self.command:
            self.write('S')
            self.phase='stopping'
            self.deadline=now+.5
        elif self.phase=='idle' and desired!=(0,0):
            self.write(f'V {desired[0]} {desired[1]} {PULSE_MS}')
            self.command=desired
            self.counts=[0,0]
            self.phase='active'
            self.deadline=now+.8


def run(portnum):
    import serial
    from serial.tools import list_ports
    ports=[p.device for p in list_ports.comports() if (p.vid,p.pid)==(0x1A86,0x7523)]
    if len(ports)!=1:
        raise RuntimeError(f'Expected one CH340 Arduino; found {ports}')
    print('Arduino:',ports[0],flush=True)
    with serial.Serial(ports[0],115200,timeout=0,write_timeout=.2,exclusive=True) as arduino:
        driver=Driver(arduino)
        server=None
        try:
            driver.wait_line('RPOD WHEEL PI BENCH READY',5)
            driver.write('S')
            driver.wait_line('STOPPED',1)
            server=ThreadingHTTPServer(('127.0.0.1',portnum),Handler)
            server.daemon_threads=True
            threading.Thread(target=server.serve_forever,daemon=True).start()
            with LOCK:
                STATE.update(ready=True,status='Ready / disarmed')
            print(f'READY: http://localhost:{portnum} via SSH tunnel. Ctrl+C to exit.',flush=True)
            while True:
                now=time.monotonic()
                with LOCK:
                    if now-STATE['seen']>LEASE:
                        STATE.update(armed=False,keys='')
                    armed=STATE['armed']
                    desired=wheels(STATE['keys']) if armed else (0,0)
                    STATE['status']='Driving' if desired!=(0,0) else 'Enabled / stopped' if armed else 'Ready / disarmed'
                driver.step(desired,now)
                time.sleep(.015)
        finally:
            with LOCK:
                STATE.update(armed=False,ready=False,keys='',status='Stopped / offline')
            try:
                driver.write('S')
            except Exception as exc:
                print('Stop delivery failed:',exc,flush=True)
            if server is not None:
                server.shutdown()
                server.server_close()
            print('Turn motor board OFF.',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8010)
    args=parser.parse_args()
    try:
        run(args.port)
    except KeyboardInterrupt:
        print('Operator interrupted. Turn motor board OFF.')
    except Exception as exc:
        print('Controller stopped:',exc,'— turn motor board OFF.')
        raise SystemExit(1)
