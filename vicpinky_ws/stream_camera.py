import cv2
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

class CamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-type','multipart/x-mixed-replace; boundary=--jpgboundary')
            self.end_headers()
            cap = cv2.VideoCapture(0)
            while True:
                ret, frame = cap.read()
                if not ret: break
                ret, jpeg = cv2.imencode('.jpg', frame)
                self.wfile.write(b'--jpgboundary\r\n')
                self.send_header('Content-type','image/jpeg')
                self.send_header('Content-length',str(len(jpeg.tobytes())))
                self.end_headers()
                self.wfile.write(jpeg.tobytes())
                self.wfile.write(b'\r\n')
            cap.release()

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): pass

server = ThreadedHTTPServer(('0.0.0.0', 8080), CamHandler)
print("성공! 로컬 PC의 크롬/사파리 브라우저에서 http://192.168.5.1:8080 으로 접속하세요.")
server.serve_forever()
