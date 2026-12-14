import json, sqlite3, time, threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DB_FILE = 'inventory.db'

# Starting stock for each tag. Change these to the real amounts.
START_STOCK = {
    0: ('Aluminium', 120, 'kg'),
    1: ('Steel', 250, 'kg'),
    2: ('Copper', 80, 'kg'),
    3: ('Plastic', 300, 'pieces'),
    4: ('Wood', 45, 'planks'),
    5: ('Glass', 60, 'sheets'),
    6: ('Rubber', 150, 'kg'),
}

SCAN_EVERY = 10  # save a tag's scan at most once every 10 seconds


def now():
    return time.strftime('%Y-%m-%d %H:%M:%S')


class InventoryRecord(Node):
    def __init__(self):
        super().__init__('inventory_record')
        self.db = sqlite3.connect(DB_FILE, check_same_thread=False)
        self.lock = threading.Lock()
        c = self.db.cursor()
        c.execute('''CREATE TABLE IF NOT EXISTS stock (
            tag INTEGER PRIMARY KEY, material TEXT, unit TEXT,
            total REAL, used REAL, last_seen TEXT, last_distance REAL)''')
        c.execute('''CREATE TABLE IF NOT EXISTS scans (
            time TEXT, tag INTEGER, material TEXT, distance REAL)''')
        c.execute('''CREATE TABLE IF NOT EXISTS taken (
            time TEXT, tag INTEGER, material TEXT, amount REAL, remaining REAL)''')
        for tag, (mat, total, unit) in START_STOCK.items():
            c.execute('INSERT OR IGNORE INTO stock (tag, material, unit, total, used) VALUES (?,?,?,?,0)',
                      (tag, mat, unit, total))
        self.db.commit()
        self.last_saved = {}

        self.stock_pub = self.create_publisher(String, '/inventory/stock', 10)
        self.create_subscription(String, '/inventory/scans', self.on_scan, 10)
        self.create_subscription(String, '/inventory/take', self.locked(self.on_take), 10)
        self.create_timer(2.0, self.locked(self.publish_stock))
        self.get_logger().info(f'Inventory record running. Saving to {DB_FILE}')
        self.print_stock()

    def locked(self, fn):
        def run(*args):
            with self.lock:
                fn(*args)
        return run

    def on_scan(self, msg):
        with self.lock:
            self._on_scan(msg)

    def _on_scan(self, msg):
        data = json.loads(msg.data)
        t = data.get('time', now())
        c = self.db.cursor()
        for s in data.get('scans', []):
            tag = s['tag']
            c.execute('UPDATE stock SET last_seen=?, last_distance=? WHERE tag=?', (t, s['distance_m'], tag))
            if time.time() - self.last_saved.get(tag, 0) >= SCAN_EVERY:
                c.execute('INSERT INTO scans VALUES (?,?,?,?)', (t, tag, s['material'], s['distance_m']))
                self.last_saved[tag] = time.time()
        self.db.commit()

    def on_take(self, msg):
        # Message text looks like: "1 20"  (tag 1, take 20)
        try:
            tag_s, amount_s = msg.data.split()
            tag, amount = int(tag_s), float(amount_s)
        except ValueError:
            self.get_logger().warn(f'Could not read "{msg.data}". Use: tag amount, for example "1 20"')
            return
        c = self.db.cursor()
        row = c.execute('SELECT material, unit, total, used FROM stock WHERE tag=?', (tag,)).fetchone()
        if row is None:
            self.get_logger().warn(f'No tag {tag} in stock')
            return
        mat, unit, total, used = row
        remaining = total - used
        if amount > remaining:
            self.get_logger().warn(f'Only {remaining:g} {unit} of {mat} left, cannot take {amount:g}')
            return
        used += amount
        remaining = total - used
        c.execute('UPDATE stock SET used=? WHERE tag=?', (used, tag))
        c.execute('INSERT INTO taken VALUES (?,?,?,?,?)', (now(), tag, mat, amount, remaining))
        self.db.commit()
        self.get_logger().info(f'Took {amount:g} {unit} of {mat} (tag {tag}). {remaining:g} {unit} left.')
        self.publish_stock()

    def stock_rows(self):
        rows = self.db.execute('SELECT tag, material, unit, total, used, last_seen, last_distance FROM stock ORDER BY tag').fetchall()
        return [{'tag': r[0], 'material': r[1], 'unit': r[2], 'total': r[3], 'used': r[4],
                 'remaining': r[3] - r[4], 'last_seen': r[5], 'distance_m': r[6]} for r in rows]

    def publish_stock(self):
        out = String()
        out.data = json.dumps({'time': now(), 'stock': self.stock_rows()})
        self.stock_pub.publish(out)

    def print_stock(self):
        lines = [f"tag {r['tag']} {r['material']}: {r['remaining']:g} of {r['total']:g} {r['unit']} left" for r in self.stock_rows()]
        self.get_logger().info('\n' + '\n'.join(lines))


def keyboard(node):
    print('To take stock, type the tag and amount here and press Enter, for example: 1 20')
    while True:
        try:
            line = input().strip()
        except EOFError:
            return
        if line:
            msg = String()
            msg.data = line
            with node.lock:
                node.on_take(msg)


rclpy.init()
node = InventoryRecord()
threading.Thread(target=keyboard, args=(node,), daemon=True).start()
rclpy.spin(node)
