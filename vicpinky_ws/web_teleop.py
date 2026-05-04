import cv2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
import threading
import urllib.parse

class TeleopNode(Node):
    def __init__(self):
        super().__init__('web_teleop_node')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
    
    def send_cmd(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.publisher_.publish(msg)

ros_node = None

HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
    <title>VICPINKY Teleop</title>
    <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
    <style>
        body { 
            font-family: monospace; 
            text-align: center; 
            background: #111; 
            color: #0f0; 
            margin: 0; padding: 20px;
            touch-action: manipulation;
        }
        h2 { margin-bottom: 20px; color: #00f0ff; }
        .container { display: flex; flex-direction: column; align-items: center; justify-content: center; }
        .camera { 
            border: 2px solid #333; border-radius: 8px; 
            margin-bottom: 20px; max-width: 100%; height: auto;
        }
        .controls {
            background: #222; padding: 20px; border-radius: 8px;
            border: 1px solid #444; user-select: none; display: inline-block;
        }
        .row { display: flex; justify-content: center; gap: 10px; margin-bottom: 10px; }
        .btn { 
            width: 60px; height: 60px; font-size: 20px; font-weight: bold;
            background: #333; border: 1px solid #555; color: white; 
            border-radius: 8px; cursor: pointer; display: flex; align-items: center; justify-content: center;
        }
        .btn:active, .btn.active { background: #0f0; color: #000; transform: scale(0.95); }
        .status { margin-top: 15px; color: #fff; font-size: 16px; }
        .info { margin-top: 20px; color: #888; font-size: 14px; white-space: pre-line; line-height: 1.5; text-align: left; display: inline-block;}
    </style>
</head>
<body>
    <div class="container">
        <h2>🤖 VICPINKY TELEOP_TWIST_KEYBOARD</h2>
        <img class="camera" src="/stream.mjpg" width="640" height="480" />
        
        <div class="controls">
            <div class="row">
                <div class="btn" id="btn-u" onclick="handleKey('u')">u</div>
                <div class="btn" id="btn-i" onclick="handleKey('i')">i</div>
                <div class="btn" id="btn-o" onclick="handleKey('o')">o</div>
            </div>
            <div class="row">
                <div class="btn" id="btn-j" onclick="handleKey('j')">j</div>
                <div class="btn" id="btn-k" onclick="handleKey('k')">k</div>
                <div class="btn" id="btn-l" onclick="handleKey('l')">l</div>
            </div>
            <div class="row">
                <div class="btn" id="btn-m" onclick="handleKey('m')">m</div>
                <div class="btn" id="btn-comma" onclick="handleKey(',')">,</div>
                <div class="btn" id="btn-dot" onclick="handleKey('.')">.</div>
            </div>
            <div class="status" id="status">Speed: 0.50 | Turn: 1.00</div>
        </div>
        <div class="info">
q/z : increase/decrease max speeds by 10%
w/x : increase/decrease only linear speed by 10%
e/c : increase/decrease only angular speed by 10%
            
👉 Press 'K' to force stop.
        </div>
    </div>

    <script>
        let speed = 0.5;
        let turn = 1.0;
        let x = 0;
        let th = 0;

        const moveBindings = {
            'i': [1, 0], 'o': [1, -1], 'j': [0, 1], 'l': [0, -1],
            'u': [1, 1], ',': [-1, 0], '.': [-1, 1], 'm': [-1, -1],
            'k': [0, 0]
        };

        const speedBindings = {
            'q': [1.1, 1.1], 'z': [0.9, 0.9],
            'w': [1.1, 1.0], 'x': [0.9, 1.0],
            'e': [1.0, 1.1], 'c': [1.0, 0.9]
        };

        function publishCmd() {
            const lin = x * speed;
            const ang = th * turn;
            fetch(`/cmd?linear=${lin}&angular=${ang}`).catch(e=>{});
        }
        
        function updateStatus() {
            document.getElementById('status').innerText = `Speed: ${speed.toFixed(2)} | Turn: ${turn.toFixed(2)}`;
        }

        function highlight(key) {
            let id = 'btn-' + key;
            if(key === ',') id = 'btn-comma';
            if(key === '.') id = 'btn-dot';
            const btn = document.getElementById(id);
            if(btn) {
                btn.classList.add('active');
                setTimeout(() => btn.classList.remove('active'), 150);
            }
        }

        function handleKey(key) {
            if (moveBindings[key]) {
                x = moveBindings[key][0];
                th = moveBindings[key][1];
                highlight(key);
            } 
            else if (speedBindings[key]) {
                speed = speed * speedBindings[key][0];
                turn = turn * speedBindings[key][1];
                updateStatus();
                highlight(key);
            }
        }

        // 오리지널 teleop처럼 10Hz 주기로 계속 퍼블리시
        setInterval(publishCmd, 100);

        // 키보드 이벤트 연결
        document.addEventListener('keydown', (e) => {
            if(e.repeat) return; // 꾹 누르고 있을 때 중복 인식 방지
            handleKey(e.key.toLowerCase());
        });
    </script>
</body>
</html>
"""

class WebHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args): pass

    def do_GET(self):
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-type','text/html')
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode('utf-8'))
            
        elif self.path == '/stream.mjpg':
            self.send_response(200)
            self.send_header('Content-type','multipart/x-mixed-replace; boundary=--jpgboundary')
            self.end_headers()
            while True:
                ret, frame = cap.read()
                if not ret: break
                ret, jpeg = cv2.imencode('.jpg', frame)
                try:
                    self.wfile.write(b'--jpgboundary\r\n')
                    self.send_header('Content-type','image/jpeg')
                    self.send_header('Content-length',str(len(jpeg.tobytes())))
                    self.end_headers()
                    self.wfile.write(jpeg.tobytes())
                    self.wfile.write(b'\r\n')
                except:
                    break
                
        elif self.path.startswith('/cmd'):
            parsed = urllib.parse.urlparse(self.path)
            query = urllib.parse.parse_qs(parsed.query)
            try:
                lin = float(query.get('linear', ['0'])[0])
                ang = float(query.get('angular', ['0'])[0])
                if ros_node: ros_node.send_cmd(lin, ang)
            except: pass
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'OK')

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): pass

def ros_spin(): rclpy.spin(ros_node)

if __name__ == '__main__':
    rclpy.init()
    ros_node = TeleopNode()
    threading.Thread(target=ros_spin, daemon=True).start()
    
    global cap
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    server = ThreadedHTTPServer(('0.0.0.0', 8080), WebHandler)
    print("=======================================")
    print("🚀 ROS 2 Web Teleop (Classic Keyboard) Started!")
    print("✅ PC 브라우저에서 새로고침 하세요: http://192.168.5.1:8080")
    print("=======================================")
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        cap.release()
        ros_node.destroy_node()
        rclpy.shutdown()
