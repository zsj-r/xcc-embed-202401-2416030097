#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""串口上报与手机网页监测 —— 上位机服务

职责：
  1. 后台独占串口，读取 STM32 发出的 ENV / ERR / ACK / TIME 文本消息；
  2. 缓存最新有效样本、接收时间与最多 180 条历史（重启不保留）；
  3. 提供 HTTP 8765：GET / 页面、GET /api/data 缓存、POST /api/sync 校时排队；
  4. 校时事务：0xFF 逐字节探测并等待 INVALID 补齐边界，再发 7 字节电脑时间，
     只认实际日期包的 TIME,OK；HTTP 202 只表示排队，不代表校时成功。

启动：
  py -m pip install -r requirements.txt
  py server.py --list
  py server.py --port COM10 --http 8765
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:  # pragma: no cover
    print(f"缺少 pyserial（{exc}），请先运行: py -m pip install -r requirements.txt", file=sys.stderr)
    raise SystemExit(2)

STALE_SECONDS = 7.0
HISTORY_LIMIT = 180
SYNC_DEADLINE = 3.0
PROBE_BYTE = 0xFF
PROBE_MAX = 7
BAUDRATE = 115200

# ---- 共享状态（均由 state_lock 保护，事件队列单独线程安全） ----
state_lock = threading.Lock()
event_queue: "queue.Queue[tuple[str, object]]" = queue.Queue()
write_lock = threading.Lock()

ser: "serial.Serial | None" = None
port_name = ""
connected = False
last_error = ""
last_ack = None

latest = None            # {"seq":int,"temp":float,"humi":float,"received":str,"ts":float}
history = []             # 最多 180 条，按接收顺序
sensor_status = "unknown"  # unknown / ok / error
last_valid_ts = 0.0
sync_state = "idle"      # idle / probing / waiting / success / failed
sync_detail = ""
sync_thread = None
stop_event = threading.Event()


def now_iso() -> str:
    return dt.datetime.now().isoformat(timespec="seconds")


def set_sync(state: str, detail: str = "") -> None:
    global sync_state, sync_detail
    with state_lock:
        sync_state = state
        sync_detail = detail


def is_syncing() -> bool:
    with state_lock:
        return sync_state in ("probing", "waiting")


def push_event(kind: str, payload=None) -> None:
    # 只有校时事务进行时才需要把事件交给校时线程，避免队列无限增长
    if is_syncing():
        event_queue.put((kind, payload))


def open_port() -> bool:
    global ser, connected, last_error
    try:
        s = serial.Serial(port_name, BAUDRATE, timeout=0.2, write_timeout=1.0)
        s.reset_input_buffer()
        s.reset_output_buffer()
        with state_lock:
            ser = s
            connected = True
            last_error = ""
        print(f"[串口] 已连接 {port_name} @ {BAUDRATE}", flush=True)
        return True
    except Exception as exc:
        with state_lock:
            connected = False
            last_error = str(exc)
        return False


def close_port() -> None:
    global ser, connected
    with write_lock:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        ser = None
    with state_lock:
        connected = False


def serial_reader() -> None:
    """后台读串口：按行解析业务消息。一个程序独占串口，网页只读缓存。"""
    global latest, sensor_status, last_valid_ts, last_ack
    buf = bytearray()
    while not stop_event.is_set():
        with state_lock:
            s = ser
        if s is None or not s.is_open:
            time.sleep(0.5)
            if not open_port():
                continue
            continue
        try:
            chunk = s.read(256)
        except Exception as exc:
            with state_lock:
                last_error = str(exc)
            close_port()
            continue
        if not chunk:
            continue
        buf.extend(chunk)
        while b"\n" in buf:
            raw, _, buf = buf.partition(b"\n")
            line = raw.strip().decode("ascii", errors="ignore")
            if not line:
                continue
            parts = line.split(",")
            kind = parts[0]
            if kind == "ENV" and len(parts) == 5 and parts[4] == "OK":
                try:
                    seq = int(parts[1])
                    temp = float(parts[2])
                    humi = float(parts[3])
                except ValueError:
                    continue
                ts = time.time()
                item = {"seq": seq, "temp": temp, "humi": humi,
                        "received": now_iso(), "ts": ts}
                with state_lock:
                    latest = item
                    history.append(dict(item))
                    if len(history) > HISTORY_LIMIT:
                        del history[: len(history) - HISTORY_LIMIT]
                    sensor_status = "ok"
                    last_valid_ts = ts
                push_event("ENV", item)
                print(f"[ENV] #{seq} T={temp} H={humi}", flush=True)
            elif kind == "ERR" and len(parts) >= 3:
                code = parts[2]
                with state_lock:
                    # 失败不改变 latest / last_valid_ts：保留旧读数及接收时间
                    sensor_status = "error"
                push_event("ERR", code)
                print(f"[ERR] DHT11 code={code}", flush=True)
            elif kind == "ACK" and len(parts) == 2:
                try:
                    n = int(parts[1])
                except ValueError:
                    continue
                with state_lock:
                    last_ack = n
                push_event("ACK", n)
            elif kind == "TIME" and len(parts) == 2:
                result = parts[1]
                push_event("TIME", result)
                print(f"[TIME] {result}", flush=True)
            elif kind == "INVALID":
                push_event("INVALID", None)
                print("[INVALID] 探测/非法组", flush=True)
            else:
                print(f"[串口] {line}", flush=True)


def wait_event(kind: str, timeout: float):
    """在校时事务中等待指定类型的事件，返回 payload；超时返回 None。"""
    end = time.monotonic() + timeout
    while True:
        remain = end - time.monotonic()
        if remain <= 0:
            return None, False
        try:
            k, payload = event_queue.get(timeout=min(remain, 0.05))
        except queue.Empty:
            continue
        if k == kind:
            return payload, True
        # 其他事件（ACK 等）丢弃，避免堆积干扰后续等待


def sync_worker() -> None:
    """校时事务：0xFF 探测补齐边界 -> 7 字节电脑时间 -> 只认 TIME,OK。"""
    global ser
    set_sync("probing", "等待 0xFF 探测确认边界")
    with state_lock:
        s = ser
        ok = connected and s is not None and s.is_open
    if not ok:
        set_sync("failed", "串口未连接，无法校时")
        return
    deadline = time.monotonic() + SYNC_DEADLINE
    got_invalid = False
    try:
        with write_lock:
            # 1) 逐字节探测：板子每收满 7 字节回 INVALID，收到即说明边界已归零
            for _ in range(PROBE_MAX):
                if time.monotonic() >= deadline or stop_event.is_set():
                    break
                s.write(bytes([PROBE_BYTE]))
                s.flush()
                _, found = wait_event("INVALID", 0.25)
                if found:
                    got_invalid = True
                    break
            if not got_invalid:
                set_sync("failed", "探测超时，未收到 INVALID；检查串口连线")
                return
            if time.monotonic() >= deadline:
                set_sync("failed", "校时事务超过 3 秒")
                return
            # 2) 真正的 7 字节电脑本地日期时间
            now = dt.datetime.now()
            if not 2000 <= now.year <= 2099:
                set_sync("failed", "年份超出协议范围 2000-2099")
                return
            packet = bytes((now.year - 2000, now.month, now.day,
                            now.isoweekday(), now.hour, now.minute, now.second))
            set_sync("waiting", "已发送日期，等待开发板 TIME 确认")
            s.write(packet)
            s.flush()
            result, found = wait_event("TIME", max(0.05, deadline - time.monotonic()))
            if not found:
                set_sync("failed", "等待 TIME 超时（3 秒截止）")
            elif result == "OK":
                set_sync("success", f"校时成功 {now.isoformat(timespec='seconds')}")
            else:
                set_sync("failed", "开发板拒绝该日期包（TIME,INVALID）")
    except Exception as exc:
        set_sync("failed", f"串口写入失败: {exc}")
        close_port()


def start_sync() -> tuple[int, dict]:
    global sync_thread
    with state_lock:
        if sync_state in ("probing", "waiting"):
            return 202, {"queued": False, "state": sync_state,
                         "detail": "已有校时任务进行中", "note": "202 仅表示排队，不代表校时成功"}
    event_queue.queue.clear()
    set_sync("probing", "任务已排队")
    sync_thread = threading.Thread(target=sync_worker, name="sync", daemon=True)
    sync_thread.start()
    return 202, {"queued": True, "state": "probing",
                 "detail": "校时任务已排队", "note": "HTTP 202 仅表示排队，不代表校时成功"}


def snapshot() -> dict:
    with state_lock:
        connected_now = connected
        port = port_name
        err = last_error
        st = sensor_status
        lv = dict(latest) if latest else None
        hist = [dict(x) for x in history]
        ack = last_ack
        s_state, s_detail = sync_state, sync_detail
    age = None
    stale = True
    if lv is not None:
        age = round(time.time() - lv["ts"], 1)
        stale = age > STALE_SECONDS
    else:
        stale = True
    if not connected_now:
        overall = "offline"
    elif lv is None:
        overall = "unknown"
    elif st == "error":
        overall = "error"
    elif stale:
        overall = "stale"
    else:
        overall = "online"
    return {
        "server_time": now_iso(),
        "port": port,
        "connected": connected_now,
        "last_error": err,
        "stale": stale,
        "stale_seconds": STALE_SECONDS,
        "sensor_status": st,
        "state": overall,
        "latest": lv,
        "age": age,
        "history": hist,
        "sync": {"state": s_state, "detail": s_detail},
        "last_ack": ack,
    }


PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>STM32 温湿度监测</title>
<style>
  :root{ --bg:#070d1a; --panel:#101a2e; --line:#1d3352; --cyan:#31d9ff; --green:#3ce6a5;
         --amber:#ffcb6b; --red:#ff6b81; --text:#e8f2ff; --muted:#7f97b7; }
  *{box-sizing:border-box}
  body{margin:0;background:radial-gradient(1200px 600px at 50% -10%,#12274a 0%,var(--bg) 60%);
       color:var(--text);font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;min-height:100vh}
  .wrap{max-width:520px;margin:0 auto;padding:18px 16px 40px}
  header{display:flex;align-items:center;justify-content:space-between;margin-bottom:16px}
  h1{font-size:18px;margin:0;letter-spacing:.5px}
  h1 span{color:var(--cyan)}
  .dot{width:9px;height:9px;border-radius:50%;display:inline-block;margin-right:6px;background:var(--muted)}
  .status{font-size:13px;color:var(--muted)}
  .status b{font-weight:600}
  .card{background:linear-gradient(160deg,var(--panel),#0b1424);border:1px solid var(--line);
        border-radius:16px;padding:16px;margin-bottom:14px;box-shadow:0 8px 28px rgba(0,0,0,.25)}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
  .metric .label{font-size:12px;color:var(--muted);letter-spacing:1px}
  .metric .value{font-size:44px;font-weight:700;line-height:1.15;margin-top:4px}
  .metric .unit{font-size:14px;color:var(--muted);font-weight:400}
  .temp{color:var(--cyan)} .humi{color:var(--green)}
  .meta{display:flex;justify-content:space-between;font-size:12px;color:var(--muted);margin-top:10px}
  .badge{display:inline-block;padding:3px 10px;border-radius:999px;font-size:12px;border:1px solid var(--line)}
  .online{color:var(--green);border-color:#1c6b52;background:#0e2b23}
  .stale{color:var(--amber);border-color:#6b5722;background:#2b2410}
  .error,.offline{color:var(--red);border-color:#6b2836;background:#2b1219}
  canvas{width:100%;height:110px;display:block;margin-top:6px}
  .row{display:flex;justify-content:space-between;align-items:center;font-size:13px;margin:6px 0;color:var(--muted)}
  .row b{color:var(--text);font-weight:500}
  button{width:100%;padding:13px;border:0;border-radius:12px;font-size:15px;font-weight:600;
         background:linear-gradient(90deg,#1e9fd0,#31d9ff);color:#04121e;cursor:pointer}
  button:disabled{opacity:.5;cursor:not-allowed}
  .note{font-size:11px;color:var(--muted);margin-top:8px;line-height:1.5}
  .err{color:var(--red)}
</style>
</head>
<body>
<div class="wrap">
  <header><h1>STM32 <span>温湿度监测</span></h1><div class="status" id="clock">--:--:--</div></header>
  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <span class="badge" id="state">连接中…</span>
      <span class="status" id="port">--</span>
    </div>
    <div class="grid" style="margin-top:14px">
      <div class="metric"><div class="label">温度 TEMP</div>
        <div class="value temp"><span id="temp">--</span><span class="unit"> ℃</span></div></div>
      <div class="metric"><div class="label">湿度 HUMI</div>
        <div class="value humi"><span id="humi">--</span><span class="unit"> %RH</span></div></div>
    </div>
    <div class="meta"><span>样本 #<b id="seq">--</b></span><span>接收 <b id="recv">--</b></span><span id="age"></span></div>
  </div>
  <div class="card">
    <div class="row"><span>采样趋势（最近 60 条）</span><span id="count">0 / 180</span></div>
    <canvas id="trend" width="440" height="110"></canvas>
    <div class="meta"><span>蓝=温度　绿=湿度</span><span>超过 7 秒无新样本自动标过期</span></div>
  </div>
  <div class="card">
    <div class="row"><span>串口 ACK</span><b id="ack">--</b></div>
    <div class="row"><span>校时状态</span><b id="syncState">空闲</b></div>
    <div class="row"><span>校时说明</span><b id="syncDetail">--</b></div>
    <button id="syncBtn" onclick="doSync()">点击校时（电脑本地时间）</button>
    <div class="note" id="syncNote">提示：HTTP 202 只表示任务已排队，需等待开发板返回 TIME,OK 才算校时成功。</div>
  </div>
  <div class="status" style="text-align:center">数据每 1 秒自动刷新 · 页面由电脑 HTTP 8765 提供</div>
</div>
<script>
const $=id=>document.getElementById(id);
let latestData=null;
function setState(s){const m={online:['正常','online'],stale:['数据过期','stale'],error:['传感器异常','error'],offline:['设备断开','offline'],unknown:['等待数据','stale']};
  const [txt,cls]=m[s]||['未知','stale'];$('state').textContent='● '+txt;$('state').className='badge '+cls;}
function draw(h){const c=$('trend'),g=c.getContext('2d');const w=c.width,h2=c.height;g.clearRect(0,0,w,h2);
  g.strokeStyle='#1d3352';g.lineWidth=1;for(let i=1;i<4;i++){g.beginPath();g.moveTo(0,h2*i/4);g.lineTo(w,h2*i/4);g.stroke();}
  const a=h.slice(-60);if(a.length<2)return;
  const t=a.map(x=>x.temp),hh=a.map(x=>x.humi);
  const lo=Math.min(...t,...hh)-2,hi=Math.max(...t,...hh)+2;
  function line(arr,color){g.strokeStyle=color;g.lineWidth=2;g.beginPath();arr.forEach((v,i)=>{const x=i/(arr.length-1)*w,y=h2-(v-lo)/(hi-lo)*h2;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();}
  line(t,'#31d9ff');line(hh,'#3ce6a5');}
async function refresh(){try{const r=await fetch('/api/data',{cache:'no-store'});const d=await r.json();latestData=d;
  $('clock').textContent=d.server_time.slice(11);$('port').textContent=d.connected?'串口 '+d.port:'串口断开';
  setState(d.state);
  if(d.latest){$('temp').textContent=d.latest.temp.toFixed(1);$('humi').textContent=d.latest.humi.toFixed(1);
    $('seq').textContent=d.latest.seq;$('recv').textContent=d.latest.received.slice(11);
    $('age').textContent=d.age===null?'':d.age+'s';$('age').className=d.stale?'err':'';}
  else{$('temp').textContent='--';$('humi').textContent='--';$('seq').textContent='--';$('recv').textContent='--';}
  $('count').textContent=d.history.length+' / 180';$('ack').textContent=d.last_ack??'--';
  const sm={idle:'空闲',probing:'探测边界中',waiting:'等待 TIME 确认',success:'成功',failed:'失败'};
  $('syncState').textContent=sm[d.sync.state]||d.sync.state;$('syncDetail').textContent=d.sync.detail||'--';
  $('syncDetail').className=d.sync.state==='success'?'':(d.sync.state==='failed'?'err':'');
  $('syncBtn').disabled=d.sync.state==='probing'||d.sync.state==='waiting';
  draw(d.history);
}catch(e){setState('offline');}}
async function doSync(){try{const r=await fetch('/api/sync',{method:'POST'});const d=await r.json();
  $('syncNote').textContent='HTTP '+r.status+'：'+(d.detail||'')+'。'+d.note;}catch(e){$('syncNote').textContent='请求失败：'+e;}}
refresh();setInterval(refresh,1000);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype):
        data = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self._send(200, PAGE, "text/html; charset=utf-8")
        elif path == "/api/data":
            self._send(200, json.dumps(snapshot(), ensure_ascii=False),
                       "application/json; charset=utf-8")
        elif path == "/favicon.ico":
            self._send(204, b"", "image/x-icon")
        else:
            self._send(404, "Not Found", "text/plain; charset=utf-8")

    def do_POST(self):
        if self.path.split("?", 1)[0] == "/api/sync":
            code, payload = start_sync()
            self._send(code, json.dumps(payload, ensure_ascii=False),
                       "application/json; charset=utf-8")
        else:
            self._send(404, "Not Found", "text/plain; charset=utf-8")

    def log_message(self, fmt, *args):
        if "/api/sync" in self.path:
            print("[HTTP] " + (fmt % args), flush=True)


def main() -> int:
    global port_name
    ap = argparse.ArgumentParser(description="STM32 串口上报与手机网页监测上位机")
    ap.add_argument("--port", help="串口名，例如 COM10；Windows 示例 COM10")
    ap.add_argument("--list", action="store_true", help="列出可用串口后退出")
    ap.add_argument("--http", type=int, default=8765, help="HTTP 端口，默认 8765")
    ap.add_argument("--host", default="0.0.0.0", help="监听地址，默认 0.0.0.0（手机可访问）")
    args = ap.parse_args()

    if args.list:
        ports = list(list_ports.comports())
        if not ports:
            print("未发现串口设备")
        for p in ports:
            print(f"{p.device}\t{p.description}")
        return 0
    if not args.port:
        ap.error("请指定 --port，或先运行 --list 查看串口")
    port_name = args.port

    if not open_port():
        print(f"[警告] 打开 {port_name} 失败：{last_error}；服务仍会启动并自动重试", flush=True)

    threading.Thread(target=serial_reader, name="serial-reader", daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.http), Handler)
    print(f"[HTTP] 监听 http://{args.host}:{args.http}/  本机可用 http://127.0.0.1:{args.http}/", flush=True)
    print("[提示] 串口助手请关闭，避免占用同一个 COM 口", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在退出…", flush=True)
    finally:
        stop_event.set()
        server.server_close()
        close_port()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
