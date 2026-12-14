import json, time
import rclpy, numpy as np, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String

TAG_SIZE = 0.16  # width of the black square, in metres

# Change these to the real materials
MATERIALS = {
    0: 'Aluminium',
    1: 'Steel',
    2: 'Copper',
    3: 'Plastic',
    4: 'Wood',
    5: 'Glass',
    6: 'Rubber',
}

class TagScanner(Node):
    def __init__(self):
        super().__init__('tag_scanner')
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detector = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        h = TAG_SIZE / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        self.K = None
        self.count = 0
        self.pub = self.create_publisher(String, '/inventory/scans', 10)
        self.create_subscription(CameraInfo, '/back_stereo_camera/left/camera_info', self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/back_stereo_camera/left/image_raw', self.cb, qos_profile_sensor_data)
        self.get_logger().info('Scanner running. Sending scans on /inventory/scans')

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
        scans = []
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2).astype(np.float64)
            dist = self.D
            if self.fisheye and len(self.D) >= 4:
                pts = cv2.fisheye.undistortPoints(pts.reshape(-1, 1, 2), self.K, self.D[:4], P=self.K).reshape(4, 2)
                dist = None
            ok, rvec, tvec = cv2.solvePnP(self.obj, pts, self.K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                x, y, z = tvec.flatten()
                scans.append({
                    'tag': int(i),
                    'material': MATERIALS.get(int(i), 'Unknown'),
                    'distance_m': round(float(np.linalg.norm(tvec)), 2),
                    'right_m': round(float(x), 2),
                    'up_m': round(float(-y), 2),
                    'forward_m': round(float(z), 2),
                })
        if not scans:
            return
        scans.sort(key=lambda s: s['tag'])
        out = String()
        out.data = json.dumps({'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'scans': scans})
        self.pub.publish(out)
        self.get_logger().info('Sent scan of tags ' + str([s['tag'] for s in scans]))

rclpy.init()
rclpy.spin(TagScanner())
