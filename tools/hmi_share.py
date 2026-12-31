#!/usr/bin/env python3
"""HMI 창 화면을 실시간 동영상(H.264)으로 브라우저에 보여 줌 (보기 전용). HMI 와 별개 프로세스이고 HMI·로봇에 아무것도 보내지 않음.

WM_CLASS 가 paving_hmi 인 창(본 창 + 팝업)만 캡처. 위에 겹친 다른 창·바탕화면은 안 나감. 최소화하면 캡처할 수 없음.
보는 사람이 있을 때만 캡처·인코딩. 
  같은 네트워크: python3 tools/hmi_share.py --lan   (주소·비밀번호를 출력, 끝내기 Ctrl+C)
  바깥 네트워크: tools/hmi_ngrok.sh
"""
import argparse
import base64
import ctypes as C
import hmac
import os
import re
import secrets
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QGuiApplication, QImage, QPainter

PAGE = """<!doctype html><html lang=ko><meta charset=utf-8><title>HMI 화면 (보기 전용)</title>
<style>html,body{margin:0;height:100%;background:#111;color:#fff;font:16px sans-serif;overflow:hidden}
body{display:flex;flex-direction:column}video{flex:1;min-height:0;width:100%}
#m{position:fixed;top:0;left:0;right:0;padding:10px;background:#b00020;text-align:center}#m:empty{display:none}</style>
<video id=v muted autoplay playsinline></video><div id=m>연결 중...</div><script>
const $=i=>document.getElementById(i),v=$("v"),MIME='video/mp4; codecs="avc1.42E028"';
const say=t=>$("m").textContent=t,wait=ms=>new Promise(r=>setTimeout(r,ms));
let last=0;
async function play(){for(;;){const c=new AbortController();last=Date.now();
 const dog=setInterval(()=>{if(Date.now()-last>6000)c.abort();},1000);
 try{const ms=new MediaSource();v.src=URL.createObjectURL(ms);await new Promise(r=>ms.onsourceopen=r);
  const sb=ms.addSourceBuffer(MIME),idle=()=>sb.updating?new Promise(r=>sb.addEventListener("updateend",r,{once:true})):0;
  const r=await fetch("/stream",{signal:c.signal});if(!r.ok)throw 0;const rd=r.body.getReader();
  for(;;){const x=await rd.read();if(x.done)break;last=Date.now();sb.appendBuffer(x.value);await idle();
   if(sb.buffered.length){const s=sb.buffered.start(0),e=sb.buffered.end(sb.buffered.length-1);
    if(e-v.currentTime>2||v.currentTime<s)v.currentTime=Math.max(s,e-0.3);
    if(v.paused)v.play().catch(()=>{});say("");
    if(e-s>60){sb.remove(0,e-20);await idle();}}}
 }catch(e){}
 clearInterval(dog);c.abort();say("연결 끊김: 지금 보이는 화면은 예전 것입니다. 다시 연결하는 중");await wait(2000);}}
play();</script></html>"""


def sh(*a):
    try:
        return subprocess.run(a, capture_output=True, text=True, errors="replace", timeout=3).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ""


class XImage(C.Structure):
    _fields_ = [("width", C.c_int), ("height", C.c_int), ("xoffset", C.c_int), ("format", C.c_int), ("data", C.c_void_p),
                ("byte_order", C.c_int), ("bitmap_unit", C.c_int), ("bitmap_bit_order", C.c_int), ("bitmap_pad", C.c_int),
                ("depth", C.c_int), ("bytes_per_line", C.c_int), ("bits_per_pixel", C.c_int)]


class WindowGrabber:
    """창 자신의 그림(XComposite)만 읽음. 화면을 찍는 방식(QScreen.grabWindow)은 위에 겹친 다른 창까지 나가서 쓰지 않음.
    한 스레드에서만 쓸 것."""

    def __init__(self):
        self.x, self.xc = C.CDLL("libX11.so.6"), C.CDLL("libXcomposite.so.1")
        x, xc, L, P, I = self.x, self.xc, C.c_ulong, C.c_void_p, C.c_int
        x.XOpenDisplay.argtypes, x.XOpenDisplay.restype = [C.c_char_p], P
        x.XDefaultRootWindow.argtypes, x.XDefaultRootWindow.restype = [P], L
        x.XSync.argtypes = [P, I]
        x.XFree.argtypes = [P]
        x.XFreePixmap.argtypes = [P, L]
        x.XQueryTree.argtypes = [P, L, C.POINTER(L), C.POINTER(L), C.POINTER(P), C.POINTER(C.c_uint)]
        x.XGetGeometry.argtypes = [P, L, C.POINTER(L)] + [C.POINTER(I)] * 2 + [C.POINTER(C.c_uint)] * 4
        x.XTranslateCoordinates.argtypes = [P, L, L, I, I, C.POINTER(I), C.POINTER(I), C.POINTER(L)]
        x.XGetImage.argtypes = [P, L, I, I, C.c_uint, C.c_uint, L, I]
        x.XGetImage.restype = C.POINTER(XImage)
        xc.XCompositeNameWindowPixmap.argtypes, xc.XCompositeNameWindowPixmap.restype = [P, L], L
        xc.XCompositeRedirectWindow.argtypes = [P, L, I]
        self.err = 0
        kind = C.CFUNCTYPE(I, P, P)
        self.on_err = kind(self.note_error)            # 창이 막 닫힌 때의 X 오류로 죽지 않게
        x.XSetErrorHandler.argtypes = [kind]
        x.XSetErrorHandler(self.on_err)
        self.d = x.XOpenDisplay(None)
        if not self.d:
            raise SystemExit("화면(DISPLAY)에 연결할 수 없습니다")
        self.root, self.tops = x.XDefaultRootWindow(self.d), {}

    def note_error(self, *_):
        self.err += 1
        return 0

    def top(self, w):
        """창 틀까지 거슬러 올라간 최상위 창."""
        while True:
            root, parent, kids, n = C.c_ulong(), C.c_ulong(), C.c_void_p(), C.c_uint()
            if not self.x.XQueryTree(self.d, w, C.byref(root), C.byref(parent), C.byref(kids), C.byref(n)):
                return None
            if kids:
                self.x.XFree(kids)
            if parent.value in (0, root.value):
                return w
            w = parent.value

    def offset(self, w, to):
        a, b, c = C.c_int(), C.c_int(), C.c_ulong()
        self.x.XTranslateCoordinates(self.d, w, to, 0, 0, C.byref(a), C.byref(b), C.byref(c))
        return a.value, b.value

    def grab(self, w):
        """(화면 x, y, QImage). 못 읽으면 None (다른 방법으로 대신하지 않음)."""
        x, d = self.x, self.d
        self.err = 0
        top = self.top(w)
        if not top:
            return None
        if self.tops.get(w) != top:                    # 전체 화면이어도 창 그림이 따로 남게 함
            self.xc.XCompositeRedirectWindow(d, top, 0)
            self.tops[w] = top
        g = [C.c_ulong(), C.c_int(), C.c_int(), C.c_uint(), C.c_uint(), C.c_uint(), C.c_uint()]
        x.XGetGeometry(d, w, *[C.byref(v) for v in g])
        (ox, oy), (rx, ry) = self.offset(w, top), self.offset(w, self.root)
        x.XSync(d, 0)
        if self.err:
            return None
        pix = self.xc.XCompositeNameWindowPixmap(d, top)
        x.XSync(d, 0)
        if self.err:
            return None
        p = x.XGetImage(d, pix, ox, oy, g[3].value, g[4].value, 0xFFFFFFFF, 2)
        img = None
        if p:
            i = p.contents
            if i.bits_per_pixel == 32:
                raw = C.string_at(i.data, i.bytes_per_line * i.height)
                img = QImage(raw, i.width, i.height, i.bytes_per_line, QImage.Format_RGB32).copy()
            x.XFree(i.data)
            x.XFree(p)
        x.XFreePixmap(d, pix)
        x.XSync(d, 0)
        return (rx, ry, img) if img is not None else None


class Share:
    def __init__(self, args):
        self.a, self.cond = args, threading.Condition()
        self.frame, self.seq, self.viewers, self.wins = None, 0, 0, []
        self.x = WindowGrabber()
        threading.Thread(target=self.watch, daemon=True).start()

    def watch(self):
        """창 목록은 0.5초마다 따로 찾음 (캡처를 늦추지 않게)."""
        while True:
            if self.viewers:
                self.wins = self.windows()
            time.sleep(0.5)

    def windows(self):
        """HMI 창 id, 아래 것부터."""
        out = []
        for w in re.findall(r"0x[0-9a-f]+", sh("xprop", "-root", "_NET_CLIENT_LIST_STACKING")):
            if f'"{self.a.wm_class}"' not in sh("xprop", "-id", w, "WM_CLASS"):
                continue
            if "IsViewable" in sh("xwininfo", "-id", w):
                out.append(int(w, 16))
        return out

    def grab(self):
        if not self.viewers:
            return
        pics = [p for w in self.wins if (p := self.x.grab(w))]
        W, H = self.a.width, self.a.height
        img = QImage(W, H, QImage.Format_RGB32)
        img.fill(Qt.black)
        q = QPainter(img)
        if pics:
            x0, y0 = min(p[0] for p in pics), min(p[1] for p in pics)
            w = max(x + p.width() for x, _, p in pics) - x0
            h = max(y + p.height() for _, y, p in pics) - y0
            k = min(W / w, H / h)
            q.setRenderHint(QPainter.SmoothPixmapTransform)
            q.translate((W - w * k) / 2, (H - h * k) / 2)
            q.scale(k, k)
            for x, y, p in pics:
                q.drawImage(x - x0, y - y0, p)
        else:
            q.setPen(Qt.white)
            q.setFont(QFont("Sans", 28))
            q.drawText(img.rect(), Qt.AlignCenter, "HMI 창을 찾을 수 없습니다 (꺼짐 또는 최소화)")
        q.end()
        data = img.constBits().asstring(img.byteCount())
        with self.cond:
            self.frame, self.seq = data, self.seq + 1
            self.cond.notify_all()

    def feed(self, pipe):
        """새 프레임을 ffmpeg 에 넣음. 보는 쪽이 느려 밀리면 중간 프레임은 건너뜀."""
        seq = self.seq
        try:
            while True:
                with self.cond:
                    if not self.cond.wait_for(lambda: self.seq != seq, timeout=5.0):
                        break
                    data, seq = self.frame, self.seq
                pipe.write(data)
        except (OSError, ValueError):
            pass
        try:
            pipe.close()
        except OSError:
            pass


def lan_password(path="~/.config/paving_hmi/hmi_lan.pass"):
    """내부망 접속 비밀번호 (처음에 만들어 둠, HMI 로그인과 별개)."""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
            f.write(secrets.token_hex(4))
    with open(path) as f:
        pw = f.read().strip()
    if not pw:
        raise SystemExit(f"비밀번호 파일이 비어 있습니다: {path} (지우고 다시 실행)")
    return pw


def handler(s, password=None):
    want = "Basic " + base64.b64encode(f"viewer:{password}".encode()).decode()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_GET(self):
            if password and not hmac.compare_digest(self.headers.get("Authorization", "").encode(), want.encode()):
                self.send_response(401)
                self.send_header("WWW-Authenticate", 'Basic realm="HMI"')
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            if self.path == "/":
                b = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
            elif self.path == "/stream":
                self.stream()
            else:
                self.send_error(404)

        def stream(self):
            """보는 사람마다 ffmpeg 하나: 조각 mp4 (H.264)."""
            a = s.a
            self.connection.settimeout(15)
            cmd = ["nice", "-n", "10", "ffmpeg", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgra",
                   "-s", f"{a.width}x{a.height}", "-use_wallclock_as_timestamps", "1", "-i", "-", "-an",
                   "-vf", "format=yuv420p", "-fps_mode", "vfr", "-c:v", "libx264", "-preset", "veryfast", "-tune", "zerolatency",
                   "-threads", "2", "-profile:v", "baseline", "-level", "4.0", "-crf", str(a.crf),
                   "-maxrate", a.maxrate, "-bufsize", a.maxrate, "-g", str(int(a.fps * 2)),
                   "-movflags", "empty_moov+default_base_moof+frag_keyframe", "-frag_duration", "200000",
                   "-flush_packets", "1", "-f", "mp4", "-"]
            ff = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            with s.cond:
                s.viewers += 1
            threading.Thread(target=s.feed, args=(ff.stdin,), daemon=True).start()
            try:
                self.send_response(200)
                self.send_header("Content-Type", "video/mp4")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while data := ff.stdout.read1(65536):
                    self.wfile.write(data)
                    self.wfile.flush()
            except OSError:
                pass
            finally:
                with s.cond:
                    s.viewers -= 1
                ff.kill()
                ff.wait()
                self.close_connection = True
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--crf", type=int, default=25, help="작을수록 선명 (데이터 늘어남)")
    ap.add_argument("--maxrate", default="4M")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--wm-class", default="paving_hmi")
    ap.add_argument("--lan", action="store_true", help="같은 네트워크의 다른 PC 에서 볼 수 있게 함 (비밀번호 있음)")
    a = ap.parse_args()
    password = lan_password() if a.lan else None
    app = QGuiApplication(["hmi_share"])
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    s = Share(a)
    srv = ThreadingHTTPServer(("0.0.0.0" if a.lan else "127.0.0.1", a.port), handler(s, password))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    t = QTimer()
    t.setTimerType(Qt.PreciseTimer)
    t.timeout.connect(s.grab)
    t.start(int(1000 / a.fps))
    if a.lan:
        print("다른 PC 의 브라우저에서 (같은 네트워크 쪽 주소 하나):")
        for name, ip in re.findall(r"^\d+: (\S+)\s+inet ([\d.]+)", sh("ip", "-o", "-4", "addr", "show", "up"), re.M):
            if not name.startswith(("lo", "docker", "br-", "veth")):
                print(f"  http://{ip}:{a.port}   ({'무선' if name.startswith('wl') else '유선'})")
        print(f"아이디 viewer / 비밀번호 {password}", flush=True)
    else:
        print(f"HMI 화면 (보기 전용): http://127.0.0.1:{a.port}", flush=True)
    app.exec_()


if __name__ == "__main__":
    main()
