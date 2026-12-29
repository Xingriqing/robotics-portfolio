#!/usr/bin/env python3
import os
import tempfile
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from flask import Flask, Response, jsonify, render_template_string, send_file

app = Flask(__name__)

HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>AprilTag 图传与录像</title>
    <style>
        :root {
            color-scheme: dark;
            font-family: Arial, "Microsoft YaHei", sans-serif;
        }

        * { box-sizing: border-box; }

        body {
            min-height: 100vh;
            margin: 0;
            padding: 28px 16px;
            color: #e8edf2;
            text-align: center;
            background: #10151c;
        }

        main {
            width: min(1100px, 100%);
            margin: 0 auto;
        }

        h1 {
            margin: 0 0 20px;
            font-size: clamp(24px, 4vw, 36px);
        }

        .video-container {
            position: relative;
            overflow: hidden;
            width: 100%;
            min-height: 240px;
            border: 1px solid #34404d;
            border-radius: 12px;
            background: #05080c;
            box-shadow: 0 12px 35px rgba(0, 0, 0, 0.35);
        }

        #video-stream {
            display: block;
            width: 100%;
            height: auto;
            min-height: 240px;
            object-fit: contain;
        }

        .recording-badge {
            position: absolute;
            top: 14px;
            left: 14px;
            display: none;
            align-items: center;
            gap: 8px;
            padding: 7px 11px;
            border-radius: 999px;
            color: #fff;
            font-size: 14px;
            font-weight: 700;
            background: rgba(183, 28, 28, 0.9);
        }

        .recording-badge.visible { display: flex; }

        .recording-dot {
            width: 10px;
            height: 10px;
            border-radius: 50%;
            background: #ff5252;
            animation: pulse 1s infinite;
        }

        @keyframes pulse {
            50% { opacity: 0.35; }
        }

        .controls {
            position: sticky;
            top: 8px;
            z-index: 20;
            display: flex;
            flex-wrap: wrap;
            justify-content: center;
            gap: 12px;
            margin-bottom: 14px;
            padding: 8px;
            border-radius: 10px;
            background: rgba(16, 21, 28, 0.92);
        }

        button, .download-button {
            min-width: 145px;
            padding: 11px 18px;
            border: 0;
            border-radius: 8px;
            color: #fff;
            font-size: 16px;
            font-weight: 700;
            line-height: 22px;
            text-decoration: none;
            cursor: pointer;
            transition: transform 0.15s, opacity 0.15s;
        }

        button:hover:not(:disabled), .download-button:hover:not(.disabled) {
            transform: translateY(-1px);
        }

        button:disabled, .download-button.disabled {
            opacity: 0.42;
            cursor: not-allowed;
            pointer-events: none;
        }

        #start-recording { background: #16845b; }
        #stop-recording { background: #b62d3b; }
        .download-button { display: inline-block; background: #2868c7; }

        #status {
            min-height: 24px;
            margin: 14px 0 0;
            color: #b6c2cf;
            font-size: 14px;
        }

        .hint {
            margin: 6px 0 0;
            color: #7f8c99;
            font-size: 13px;
        }
    </style>
</head>
<body>
    <main>
        <h1>AprilTag 图传与录像</h1>
        <div class="controls">
            <button id="start-recording" type="button">开始录制</button>
            <button id="stop-recording" type="button" disabled>停止并保存</button>
            <a id="download-annotated" class="download-button disabled" aria-disabled="true">下载带标签 MP4</a>
            <a id="download-raw" class="download-button disabled" aria-disabled="true">下载原始 MP4</a>
        </div>

        <div class="video-container">
            <img id="video-stream" src="{{ url_for('video_feed') }}" alt="AprilTag 实时图传">
            <div id="recording-badge" class="recording-badge">
                <span class="recording-dot"></span>
                <span id="recording-time">录制中 00:00</span>
            </div>
        </div>

        <p id="status" role="status">正在连接图传……</p>
        <p class="hint">每次录制同时保存带标签画面和 /image_raw 原始画面；开始下一段录像时会清理上一组临时文件。</p>
    </main>

    <script>
        const streamImage = document.getElementById('video-stream');
        const startButton = document.getElementById('start-recording');
        const stopButton = document.getElementById('stop-recording');
        const annotatedDownloadButton = document.getElementById('download-annotated');
        const rawDownloadButton = document.getElementById('download-raw');
        const statusText = document.getElementById('status');
        const recordingBadge = document.getElementById('recording-badge');
        const recordingTime = document.getElementById('recording-time');

        let timerId = null;
        let recordingStartedAt = 0;

        function formatDuration(seconds) {
            const minutes = Math.floor(seconds / 60).toString().padStart(2, '0');
            const remainingSeconds = Math.floor(seconds % 60).toString().padStart(2, '0');
            return `${minutes}:${remainingSeconds}`;
        }

        function makeFilename(kind) {
            const now = new Date();
            const pad = value => value.toString().padStart(2, '0');
            const timestamp = `${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}`
                + `_${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
            return `apriltag_${kind}_${timestamp}.mp4`;
        }

        function setDownload(button, url, kind) {
            button.href = `${url}?t=${Date.now()}`;
            button.download = makeFilename(kind);
            button.classList.remove('disabled');
            button.setAttribute('aria-disabled', 'false');
        }

        function disableDownload(button) {
            button.classList.add('disabled');
            button.setAttribute('aria-disabled', 'true');
            button.removeAttribute('href');
        }

        function resetRecordingUi() {
            if (timerId !== null) {
                clearInterval(timerId);
                timerId = null;
            }
            recordingBadge.classList.remove('visible');
            startButton.disabled = false;
            stopButton.disabled = true;
        }

        async function callRecordingApi(url) {
            const response = await fetch(url, {
                method: 'POST',
                cache: 'no-store'
            });
            let payload = {};
            try {
                payload = await response.json();
            } catch (_error) {
                // The status code still provides a useful fallback error below.
            }
            if (!response.ok) {
                throw new Error(payload.error || `服务器返回 ${response.status}`);
            }
            return payload;
        }

        async function startRecording() {
            startButton.disabled = true;
            disableDownload(annotatedDownloadButton);
            disableDownload(rawDownloadButton);
            try {
                const result = await callRecordingApi('/api/recording/start');
                recordingStartedAt = Date.now();
                stopButton.disabled = false;
                recordingBadge.classList.add('visible');
                recordingTime.textContent = '录制中 00:00';
                statusText.textContent = `正在录制 MP4（${result.width} × ${result.height}，${result.fps} FPS）……`;
                timerId = setInterval(() => {
                    const elapsed = (Date.now() - recordingStartedAt) / 1000;
                    recordingTime.textContent = `录制中 ${formatDuration(elapsed)}`;
                }, 500);
            } catch (error) {
                statusText.textContent = `无法启动录像：${error.message}`;
                startButton.disabled = false;
            }
        }

        async function stopRecording() {
            stopButton.disabled = true;
            statusText.textContent = '正在生成录像文件……';
            try {
                const result = await callRecordingApi('/api/recording/stop');
                resetRecordingUi();
                if (Math.min(result.frames.annotated, result.frames.raw) < 2) {
                    statusText.textContent = '录像帧数不足：相机图传已经停止，请先修复 usb_cam。';
                    return;
                }
                setDownload(
                    annotatedDownloadButton,
                    result.download_urls.annotated,
                    'annotated'
                );
                setDownload(rawDownloadButton, result.download_urls.raw, 'raw');
                const totalSize = result.sizes_mb.annotated + result.sizes_mb.raw;
                const prefix = result.stalled ? '图传中途停止；已保存停止前的' : '已生成';
                statusText.textContent = `${prefix}两份 MP4，共 ${totalSize.toFixed(1)} MB，请分别下载。`;
            } catch (error) {
                resetRecordingUi();
                statusText.textContent = `停止录像失败：${error.message}`;
            }
        }

        streamImage.addEventListener('load', () => {
            if (startButton.disabled === false) {
                statusText.textContent = `图传已连接：${streamImage.naturalWidth} × ${streamImage.naturalHeight}`;
            }
        });
        streamImage.addEventListener('error', () => {
            if (startButton.disabled === false) {
                statusText.textContent = '图传连接失败，请确认定位和 Web 节点已经启动。';
            }
        });
        startButton.addEventListener('click', startRecording);
        stopButton.addEventListener('click', stopRecording);
    </script>
</body>
</html>
"""

node = None

@app.route('/')
def index():
    return render_template_string(HTML_TEMPLATE)

def gen_frames():
    while rclpy.ok():
        if node is not None and node.current_frame is not None:
            ret, buffer = cv2.imencode('.jpg', node.current_frame)
            if ret:
                frame = buffer.tobytes()
                node.current_jpeg = frame
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
        # Rate limit the frame yielding
        time.sleep(0.05)
        # Spin is handled in another thread, we simply wait

@app.route('/video_feed')
def video_feed():
    return Response(gen_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/snapshot')
def snapshot():
    if node is None or node.current_jpeg is None:
        return Response('No frame available', status=503, mimetype='text/plain')
    return Response(
        node.current_jpeg,
        mimetype='image/jpeg',
        headers={
            'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
            'Pragma': 'no-cache',
            'Expires': '0',
        },
    )

@app.route('/api/recording/start', methods=['POST'])
def start_recording():
    if node is None:
        return jsonify(error='ROS 图传节点尚未启动'), 503
    try:
        return jsonify(node.start_video_recording())
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409

@app.route('/api/recording/stop', methods=['POST'])
def stop_recording():
    if node is None:
        return jsonify(error='ROS 图传节点尚未启动'), 503
    try:
        return jsonify(node.stop_video_recording())
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409

@app.route('/api/recording/download/<kind>')
def download_recording(kind):
    if node is None:
        return jsonify(error='ROS 图传节点尚未启动'), 503
    try:
        path = node.get_recording_path(kind)
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 404
    return send_file(
        path,
        mimetype='video/mp4',
        as_attachment=True,
        download_name=f'apriltag_{kind}.mp4',
        conditional=True,
    )

class WebMonitorNode(Node):
    def __init__(self):
        super().__init__('web_monitor_node')
        self.bridge = CvBridge()
        self.current_frame = None
        self.current_jpeg = None
        self.last_frame_time = None
        self.raw_message = None
        self.raw_last_frame_time = None
        self.recording_lock = threading.Lock()
        self.annotated_writer = None
        self.raw_writer = None
        self.recording_paths = {'annotated': None, 'raw': None}
        self.recording_frame_counts = {'annotated': 0, 'raw': 0}
        self.recording_fps = 15.0
        self.next_recording_frame_times = {'annotated': None, 'raw': None}
        self.subscription = self.create_subscription(
            Image,
            '/image_annotated',
            self.image_callback,
            10)
        self.raw_subscription = self.create_subscription(
            Image,
            '/image_raw',
            self.raw_image_callback,
            10)
        self.get_logger().info("Web monitor node initialized. Exposing stream at http://0.0.0.0:5000/")
        
    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.current_frame = cv_image
            now = time.monotonic()
            self.last_frame_time = now
            with self.recording_lock:
                next_time = self.next_recording_frame_times['annotated']
                if self.annotated_writer is not None and now >= next_time:
                    self.annotated_writer.write(cv_image)
                    self.recording_frame_counts['annotated'] += 1
                    next_time += 1.0 / self.recording_fps
                    if next_time <= now:
                        next_time = now + 1.0 / self.recording_fps
                    self.next_recording_frame_times['annotated'] = next_time
        except Exception as e:
            self.get_logger().error(f"Error converting image: {e}")

    def raw_image_callback(self, msg):
        now = time.monotonic()
        self.raw_message = msg
        self.raw_last_frame_time = now
        try:
            with self.recording_lock:
                next_time = self.next_recording_frame_times['raw']
                if self.raw_writer is None or now < next_time:
                    return
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                self.raw_writer.write(cv_image)
                self.recording_frame_counts['raw'] += 1
                next_time += 1.0 / self.recording_fps
                if next_time <= now:
                    next_time = now + 1.0 / self.recording_fps
                self.next_recording_frame_times['raw'] = next_time
        except Exception as e:
            self.get_logger().error(f"Error recording raw image: {e}")

    def start_video_recording(self):
        now = time.monotonic()
        if self.current_frame is None or self.last_frame_time is None:
            raise RuntimeError('尚未收到带标签图传，无法开始录像')
        if self.raw_message is None or self.raw_last_frame_time is None:
            raise RuntimeError('尚未收到 /image_raw 原始图像，无法开始录像')
        if now - self.last_frame_time > 2.0:
            raise RuntimeError('带标签图传已经停止更新，请先修复或重启检测节点')
        if now - self.raw_last_frame_time > 2.0:
            raise RuntimeError('/image_raw 已经停止更新，请先修复或重启 usb_cam')

        with self.recording_lock:
            if self.annotated_writer is not None or self.raw_writer is not None:
                raise RuntimeError('当前已经在录像')

            for path in self.recording_paths.values():
                if path and os.path.isfile(path):
                    try:
                        os.remove(path)
                    except OSError as exc:
                        self.get_logger().warn(f'Could not remove old recording: {exc}')

            annotated_frame = self.current_frame
            raw_frame = self.bridge.imgmsg_to_cv2(
                self.raw_message, desired_encoding='bgr8')
            annotated_height, annotated_width = annotated_frame.shape[:2]
            raw_height, raw_width = raw_frame.shape[:2]
            recording_id = time.time_ns()
            annotated_path = os.path.join(
                tempfile.gettempdir(),
                f'apriltag_annotated_{recording_id}.mp4',
            )
            raw_path = os.path.join(
                tempfile.gettempdir(),
                f'apriltag_raw_{recording_id}.mp4',
            )
            annotated_writer = cv2.VideoWriter(
                annotated_path,
                cv2.VideoWriter_fourcc(*'mp4v'),
                self.recording_fps,
                (annotated_width, annotated_height),
            )
            raw_writer = cv2.VideoWriter(
                raw_path,
                cv2.VideoWriter_fourcc(*'mp4v'),
                self.recording_fps,
                (raw_width, raw_height),
            )
            if not annotated_writer.isOpened() or not raw_writer.isOpened():
                annotated_writer.release()
                raw_writer.release()
                for path in (annotated_path, raw_path):
                    if os.path.isfile(path):
                        os.remove(path)
                raise RuntimeError(
                    'OpenCV 无法创建两份 MP4，请检查系统 FFmpeg/MP4 编码支持')

            annotated_writer.write(annotated_frame)
            raw_writer.write(raw_frame)
            self.annotated_writer = annotated_writer
            self.raw_writer = raw_writer
            self.recording_paths = {
                'annotated': annotated_path,
                'raw': raw_path,
            }
            self.recording_frame_counts = {'annotated': 1, 'raw': 1}
            next_time = now + 1.0 / self.recording_fps
            self.next_recording_frame_times = {
                'annotated': next_time,
                'raw': next_time,
            }
            self.get_logger().info(
                f'Started dual MP4 recording at {self.recording_fps:.0f} FPS: '
                f'annotated={annotated_path}, raw={raw_path}')
            return {
                'width': annotated_width,
                'height': annotated_height,
                'fps': self.recording_fps,
            }

    def stop_video_recording(self):
        with self.recording_lock:
            if self.annotated_writer is None or self.raw_writer is None:
                raise RuntimeError('当前没有正在进行的录像')
            self.annotated_writer.release()
            self.raw_writer.release()
            self.annotated_writer = None
            self.raw_writer = None
            self.next_recording_frame_times = {'annotated': None, 'raw': None}
            frame_counts = dict(self.recording_frame_counts)
            paths = dict(self.recording_paths)

        sizes_bytes = {
            kind: os.path.getsize(path) if path and os.path.isfile(path) else 0
            for kind, path in paths.items()
        }
        now = time.monotonic()
        stalled = (
            self.last_frame_time is None or
            self.raw_last_frame_time is None or
            now - self.last_frame_time > 2.0 or
            now - self.raw_last_frame_time > 2.0
        )
        self.get_logger().info(
            'Stopped dual MP4 recording: '
            f'annotated={frame_counts["annotated"]} frames, '
            f'raw={frame_counts["raw"]} frames')
        return {
            'frames': frame_counts,
            'sizes_mb': {
                kind: size / 1024 / 1024
                for kind, size in sizes_bytes.items()
            },
            'download_urls': {
                'annotated': '/api/recording/download/annotated',
                'raw': '/api/recording/download/raw',
            },
            'stalled': stalled,
        }

    def get_recording_path(self, kind):
        if kind not in ('annotated', 'raw'):
            raise RuntimeError('录像类型必须是 annotated 或 raw')
        with self.recording_lock:
            if self.annotated_writer is not None or self.raw_writer is not None:
                raise RuntimeError('请先停止录像再下载')
            path = self.recording_paths[kind]
        if not path or not os.path.isfile(path):
            raise RuntimeError(f'没有可下载的 {kind} 录像')
        return path

    def close_recording(self):
        with self.recording_lock:
            if self.annotated_writer is not None:
                self.annotated_writer.release()
                self.annotated_writer = None
            if self.raw_writer is not None:
                self.raw_writer.release()
                self.raw_writer = None
            self.next_recording_frame_times = {'annotated': None, 'raw': None}

def run_flask():
    # Run flask in a separate thread so it doesn't block ROS spinning
    try:
        app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)
    except OSError as exc:
        if node is not None:
            node.get_logger().error(
                f'Web server could not listen on port 5000: {exc}. '
                'Stop the process already using port 5000 and start again.')
        if rclpy.ok():
            rclpy.shutdown()

def main(args=None):
    global node
    rclpy.init(args=args)
    node = WebMonitorNode()
    
    # Start the Flask app in a daemon thread
    flask_thread = threading.Thread(target=run_flask, daemon=True)
    flask_thread.start()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_recording()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
