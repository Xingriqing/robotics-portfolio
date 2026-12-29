#!/usr/bin/env python3
import json
import os
import select
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import tkinter as tk
    from tkinter import ttk
except ImportError:
    tk = None
    ttk = None

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class StartButtonNode(Node):
    def __init__(self):
        super().__init__('start_button_gui')

        self.declare_parameter('start_topic', '/vehicle_start')
        self.declare_parameter('ready_topic', '/vehicle_ready')
        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 8765)

        self.start_topic = self.get_parameter('start_topic').value
        self.ready_topic = self.get_parameter('ready_topic').value
        self.web_host = self.get_parameter('web_host').value
        self.web_port = int(self.get_parameter('web_port').value)
        self.ready = False
        self.ready_seen = False
        self.start_sent = False
        self.start_lock = threading.Lock()

        start_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE
        )

        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.start_pub = self.create_publisher(Bool, self.start_topic, start_qos)
        self.ready_sub = self.create_subscription(
            Bool,
            self.ready_topic,
            self.ready_callback,
            ready_qos
        )

        self.get_logger().info(
            f'Start GUI waiting for control node on {self.start_topic}.'
        )
        self.get_logger().info(
            f'Display env: DISPLAY={os.environ.get("DISPLAY")!r}, '
            f'XAUTHORITY={os.environ.get("XAUTHORITY")!r}'
        )

    def ready_callback(self, msg):
        self.ready = msg.data
        self.ready_seen = True

    def has_start_subscriber(self):
        return self.start_pub.get_subscription_count() > 0

    def publish_start(self):
        msg = Bool()
        msg.data = True
        self.start_pub.publish(msg)

    def publish_start_burst(self, count=8, interval_sec=0.04):
        for _ in range(count):
            self.publish_start()
            time.sleep(interval_sec)

    def request_start(self):
        with self.start_lock:
            if self.start_sent:
                return False
            if not self.ready:
                return False
            self.start_sent = True

        self.get_logger().info('Publishing start command...')
        self.publish_start_burst()
        self.get_logger().info('Start command sent.')
        return True


class StartButtonApp:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title('Vehicle Start')
        self.root.geometry('360x220')
        self.root.resizable(False, False)
        self.root.withdraw()

        self.window_shown = False
        self.closed = False
        self.start_burst_remaining = 0

        self.status_var = tk.StringVar(value='Connecting to control node...')
        self.detail_var = tk.StringVar(value=f'Start topic: {self.node.start_topic}')

        self.build_ui()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(50, self.poll_ros)

    def build_ui(self):
        style = ttk.Style()
        style.configure('Title.TLabel', font=('Arial', 18, 'bold'))
        style.configure('Status.TLabel', font=('Arial', 11))
        style.configure('Start.TButton', font=('Arial', 18, 'bold'), padding=12)

        frame = ttk.Frame(self.root, padding=24)
        frame.pack(fill='both', expand=True)

        title = ttk.Label(frame, text='Vehicle Ready Panel', style='Title.TLabel')
        title.pack(anchor='w')

        status = ttk.Label(
            frame,
            textvariable=self.status_var,
            style='Status.TLabel',
            wraplength=310
        )
        status.pack(anchor='w', pady=(18, 4))

        detail = ttk.Label(
            frame,
            textvariable=self.detail_var,
            foreground='#555555',
            wraplength=310
        )
        detail.pack(anchor='w', pady=(0, 18))

        self.start_button = ttk.Button(
            frame,
            text='START VEHICLE',
            style='Start.TButton',
            command=self.start_vehicle,
            state='disabled'
        )
        self.start_button.pack(fill='x')

    def show_window(self):
        if self.window_shown:
            return
        self.window_shown = True
        self.root.deiconify()
        self.root.lift()
        self.root.attributes('-topmost', True)
        self.root.after(800, lambda: self.root.attributes('-topmost', False))
        self.node.get_logger().info('Start GUI window shown.')

    def poll_ros(self):
        if self.closed:
            return

        rclpy.spin_once(self.node, timeout_sec=0.0)

        connected = self.node.has_start_subscriber()
        if connected:
            self.show_window()

        if self.node.start_sent:
            self.status_var.set('Start command sent.')
            self.detail_var.set('Vehicle task is starting.')
            self.start_button.state(['disabled'])
        elif not connected:
            self.status_var.set('Connecting to control node...')
            self.detail_var.set(f'Start topic: {self.node.start_topic}')
            self.start_button.state(['disabled'])
        elif not self.node.ready:
            self.status_var.set('Control node connected. Waiting for initialization...')
            self.detail_var.set(f'Ready topic: {self.node.ready_topic}')
            self.start_button.state(['disabled'])
        else:
            self.status_var.set('Control node initialized. Ready to start.')
            self.detail_var.set('Press START VEHICLE to publish the start signal.')
            self.start_button.state(['!disabled'])

        self.root.after(50, self.poll_ros)

    def start_vehicle(self):
        if self.node.start_sent or not self.node.ready:
            return

        self.node.start_sent = True
        self.start_burst_remaining = 8
        self.start_button.state(['disabled'])
        self.publish_start_burst()

    def publish_start_burst(self):
        if self.closed or self.start_burst_remaining <= 0:
            self.root.after(500, self.close)
            return

        self.node.publish_start()
        self.start_burst_remaining -= 1
        self.root.after(40, self.publish_start_burst)

    def close(self):
        self.closed = True
        self.root.destroy()

    def run(self):
        self.root.mainloop()


class ConsoleStartApp:
    def __init__(self, node):
        self.node = node
        self.input_stream = self.open_input_stream()
        self.last_log_time = 0.0
        self.last_status = None

    def open_input_stream(self):
        try:
            return open('/dev/tty', 'r', buffering=1)
        except Exception:
            pass

        if sys.stdin is not None:
            try:
                sys.stdin.fileno()
                return sys.stdin
            except Exception:
                pass

        return None

    def log_status(self, status):
        now = time.monotonic()
        if status == self.last_status and now - self.last_log_time < 2.0:
            return

        self.last_status = status
        self.last_log_time = now
        self.node.get_logger().info(status)

    def has_start_input(self):
        if self.input_stream is None:
            return False

        readable, _, _ = select.select([self.input_stream], [], [], 0.0)
        if not readable:
            return False

        line = self.input_stream.readline()
        if line == '':
            return False

        text = line.strip().lower()
        return text in ('', 's', 'start', 'y')

    def run(self):
        self.node.get_logger().warn(
            'No graphical display available. Falling back to terminal start mode.'
        )
        self.node.get_logger().info(
            'When ready, press Enter or type s then Enter to publish start.'
        )

        while rclpy.ok() and not self.node.start_sent:
            rclpy.spin_once(self.node, timeout_sec=0.05)

            if not self.node.has_start_subscriber():
                self.log_status(f'Waiting for control node on {self.node.start_topic}...')
                continue

            if not self.node.ready:
                self.log_status(f'Control node connected. Waiting for {self.node.ready_topic}=true...')
                continue

            if self.input_stream is None:
                self.log_status(
                    f'Ready, but no terminal input is available. Run: ros2 topic pub --once {self.node.start_topic} std_msgs/msg/Bool "{{data: true}}"'
                )
                continue

            self.log_status('Ready. Press Enter or type s then Enter to start vehicle.')
            if self.has_start_input():
                self.node.start_sent = True
                self.node.get_logger().info('Publishing start command...')
                self.node.publish_start_burst()
                self.node.get_logger().info('Start command sent.')
                return

        if self.input_stream not in (None, sys.stdin):
            try:
                self.input_stream.close()
            except Exception:
                pass


class WebStartApp:
    def __init__(self, node):
        self.node = node
        self.server = None
        self.server_thread = None
        self.console_input = ConsoleStartApp(node)

    def make_handler(self):
        app = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                return

            def send_bytes(self, status, content_type, data):
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(data)

            def send_json(self, status, payload):
                data = json.dumps(payload).encode('utf-8')
                self.send_bytes(status, 'application/json', data)

            def do_GET(self):
                if self.path == '/' or self.path.startswith('/?'):
                    self.send_bytes(200, 'text/html; charset=utf-8', app.render_page())
                    return
                if self.path == '/status':
                    self.send_json(200, app.status_payload())
                    return
                self.send_json(404, {'ok': False, 'error': 'not found'})

            def do_POST(self):
                if self.path != '/start':
                    self.send_json(404, {'ok': False, 'error': 'not found'})
                    return

                payload = app.status_payload()
                if not payload['connected']:
                    self.send_json(409, {'ok': False, 'error': 'control node not connected'})
                    return
                if not payload['ready']:
                    self.send_json(409, {'ok': False, 'error': 'control node not ready'})
                    return

                started = app.node.request_start()
                self.send_json(200, {'ok': started})

        return Handler

    def render_page(self):
        return b"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Vehicle Start</title>
  <style>
    :root { font-family: Arial, sans-serif; color: #151515; background: #f4f6f8; }
    body { margin: 0; min-height: 100vh; display: grid; place-items: center; }
    main { width: min(420px, calc(100vw - 32px)); background: white; border: 1px solid #d8dee4; border-radius: 8px; padding: 28px; box-shadow: 0 12px 36px rgba(0,0,0,.12); }
    h1 { margin: 0 0 18px; font-size: 26px; }
    #status { min-height: 48px; margin: 0 0 18px; line-height: 1.45; color: #3f4652; }
    button { width: 100%; height: 68px; border: 0; border-radius: 8px; background: #11824b; color: white; font-size: 22px; font-weight: 700; cursor: pointer; }
    button:disabled { background: #a7b1bc; cursor: not-allowed; }
    small { display: block; margin-top: 14px; color: #6d7580; line-height: 1.4; }
  </style>
</head>
<body>
  <main>
    <h1>Vehicle Start</h1>
    <p id="status">Connecting...</p>
    <button id="start" disabled>START VEHICLE</button>
    <small id="detail"></small>
  </main>
  <script>
    const statusEl = document.getElementById('status');
    const detailEl = document.getElementById('detail');
    const startBtn = document.getElementById('start');

    async function refresh() {
      try {
        const res = await fetch('/status', { cache: 'no-store' });
        const data = await res.json();
        startBtn.disabled = !(data.connected && data.ready && !data.start_sent);
        if (data.start_sent) {
          statusEl.textContent = 'Start command sent.';
          detailEl.textContent = 'Vehicle task is starting.';
        } else if (!data.connected) {
          statusEl.textContent = 'Connecting to control node...';
          detailEl.textContent = 'Start topic: ' + data.start_topic;
        } else if (!data.ready) {
          statusEl.textContent = 'Control node connected. Waiting for initialization...';
          detailEl.textContent = 'Ready topic: ' + data.ready_topic;
        } else {
          statusEl.textContent = 'Control node initialized. Ready to start.';
          detailEl.textContent = 'Press the button to publish the start signal.';
        }
      } catch (err) {
        startBtn.disabled = true;
        statusEl.textContent = 'Start page cannot reach the local start server.';
        detailEl.textContent = String(err);
      }
    }

    startBtn.addEventListener('click', async () => {
      startBtn.disabled = true;
      await fetch('/start', { method: 'POST' });
      refresh();
    });

    refresh();
    setInterval(refresh, 300);
  </script>
</body>
</html>
"""

    def status_payload(self):
        return {
            'connected': self.node.has_start_subscriber(),
            'ready': self.node.ready,
            'start_sent': self.node.start_sent,
            'start_topic': self.node.start_topic,
            'ready_topic': self.node.ready_topic,
        }

    def get_local_ip(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.connect(('8.8.8.8', 80))
            ip = sock.getsockname()[0]
            sock.close()
            return ip
        except Exception:
            return socket.gethostbyname(socket.gethostname())

    def run(self):
        try:
            self.server = ThreadingHTTPServer(
                (self.node.web_host, self.node.web_port),
                self.make_handler()
            )
        except OSError as exc:
            self.node.get_logger().warn(
                f'Cannot start web button server: {exc}. Falling back to terminal mode.'
            )
            self.console_input.run()
            return

        self.server_thread = threading.Thread(
            target=self.server.serve_forever,
            daemon=True
        )
        self.server_thread.start()

        local_ip = self.get_local_ip()
        self.node.get_logger().warn(
            'No graphical display available. Web start page is enabled.'
        )
        self.node.get_logger().info(
            f'Open http://{local_ip}:{self.node.web_port}/ to start the vehicle.'
        )
        self.node.get_logger().info(
            'Terminal fallback: when ready, press Enter or type s then Enter.'
        )

        try:
            while rclpy.ok() and not self.node.start_sent:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if (
                    self.node.has_start_subscriber()
                    and self.node.ready
                    and self.console_input.has_start_input()
                ):
                    self.node.request_start()
                    return
        finally:
            self.server.shutdown()
            self.server.server_close()


def main(args=None):
    rclpy.init(args=args)
    node = StartButtonNode()
    try:
        if tk is None or ttk is None:
            app = WebStartApp(node)
        elif not os.environ.get('DISPLAY'):
            app = WebStartApp(node)
        else:
            try:
                app = StartButtonApp(node)
            except tk.TclError as exc:
                node.get_logger().warn(f'Cannot open Tk start window: {exc}')
                app = WebStartApp(node)
        app.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
