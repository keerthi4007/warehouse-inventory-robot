import threading, time, json
import rclpy, numpy as np, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

TAG_SIZE = 0.16  # width of the black square, in metres

# Change these to the real materials and amounts
STOCK = {
    0: ('Aluminium', 120, 'kg'),
    1: ('Steel', 250, 'kg'),
    2: ('Copper', 80, 'kg'),
    3: ('Plastic', 300, 'pieces'),
    4: ('Wood', 45, 'planks'),
    5: ('Glass', 60, 'sheets'),
    6: ('Rubber', 150, 'kg'),
}

seen = {}  # tag id -> (distance in m, time last seen)
live = {}  # tag id -> real stock from inventory_record.py
LOW = 0.2  # warn when less than 20% is left

class TagDashboard(Node):
    def __init__(self):
        super().__init__('tag_dashboard')
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detector = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        h = TAG_SIZE / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        self.K = None
        self.count = 0
        self.create_subscription(CameraInfo, '/back_stereo_camera/left/camera_info', self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/back_stereo_camera/left/image_raw', self.cb, qos_profile_sensor_data)
        self.create_subscription(String, '/inventory/stock', self.stock_cb, 10)

    def stock_cb(self, msg):
        try:
            for r in json.loads(msg.data)['stock']:
                live[int(r['tag'])] = r
        except Exception as e:
            self.get_logger().warn(f'Bad stock message: {e}')

    def info_cb(self, msg):
        self.K = np.array(msg.k, np.float64).reshape(3, 3)
        self.D = np.array(msg.d, np.float64)
        self.fisheye = msg.distortion_model in ('equidistant', 'fisheye')

    def cb(self, msg):
        if self.K is None:
            return
        self.count += 1
        if self.count % 15:
            return
        ch = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        gray = cv2.cvtColor(img, cv2.COLOR_RGBA2GRAY if ch == 4 else cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2).astype(np.float64)
            dist = self.D
            if self.fisheye and len(self.D) >= 4:
                pts = cv2.fisheye.undistortPoints(pts.reshape(-1, 1, 2), self.K, self.D[:4], P=self.K).reshape(4, 2)
                dist = None
            ok, rvec, tvec = cv2.solvePnP(self.obj, pts, self.K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                seen[int(i)] = (float(np.linalg.norm(tvec)), time.time())

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Warehouse dashboard</title>
<style>
body{font-family:Segoe UI,Arial,sans-serif;background:#f4f5f7;margin:30px;color:#222}
h1{margin:0 0 4px}p{color:#666;margin:0 0 20px}
table{border-collapse:collapse;width:100%;max-width:760px;background:#fff;box-shadow:0 1px 4px #0002}
th,td{padding:12px 16px;text-align:left;border-bottom:1px solid #eee}th{background:#222;color:#fff}
.on{color:#0a7d2c;font-weight:600}.off{color:#999}.low{color:#c62828;font-weight:700}.ok{color:#0a7d2c}
</style></head><body>
<h1>Warehouse dashboard</h1><p>Tags seen by the robot's back camera, with the real stock from the inventory record. Updates every second.</p>
<table><thead><tr><th>Tag</th><th>Material</th><th>Left</th><th>Stock</th><th>Distance</th><th>Status</th></tr></thead>
<tbody id="rows"></tbody></table>
<script>
async function load(){
  const r = await fetch('/data'); const d = await r.json();
  document.getElementById('rows').innerHTML = d.map(t =>
    `<tr><td>${t.tag}</td><td>${t.material}</td><td>${t.amount} of ${t.total} ${t.unit}</td>` +
    `<td class="${t.low?'low':'ok'}">${t.live?(t.low?'LOW STOCK':'OK'):'Sample (record not running)'}</td>` +
    `<td>${t.distance===null?'-':t.distance.toFixed(2)+' m'}</td>` +
    `<td class="${t.visible?'on':'off'}">${t.visible?'Seen now':'Not in view'}</td></tr>`).join('');
}
load(); setInterval(load, 1000);
</script></body></html>"""

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/data':
            now = time.time()
            rows = []
            for tag, (mat, amount, unit) in sorted(STOCK.items()):
                d, t = seen.get(tag, (None, 0))
                total = amount
                r = live.get(tag)
                if r:
                    mat, unit, total, amount = r['material'], r['unit'], r['total'], r['remaining']
                rows.append({'tag': tag, 'material': mat, 'amount': amount, 'total': total, 'unit': unit,
                             'live': r is not None, 'low': r is not None and amount < LOW * total,
                             'distance': d, 'visible': now - t < 3})
            body = json.dumps(rows).encode()
            ctype = 'application/json'
        else:
            body = PAGE.encode()
            ctype = 'text/html'
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass

server = ThreadingHTTPServer(('127.0.0.1', 8000), Handler)
threading.Thread(target=server.serve_forever, daemon=True).start()
print('Dashboard running. Open http://localhost:8000 in your browser.')

rclpy.init()
rclpy.spin(TagDashboard())
