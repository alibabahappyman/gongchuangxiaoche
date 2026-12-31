"""Nano local TLS endpoint. Only forward team login, logout and Wi-Fi requests."""
import ipaddress
import ssl
import threading
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

ROUTES = ('/camera/login/front','/camera/logout/front','/camera/wifi/front')


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(8)
        self.request = self.server.context.wrap_socket(self.request,server_side=True)
        super().setup()

    def log_message(self,*args):
        pass

    def do_POST(self):
        if self.path not in ROUTES or self.headers.get_content_type() != 'application/json':
            return self.send_error(404)
        try:
            n = int(self.headers.get('Content-Length','0'))
            if not 0 < n <= 1024:
                return self.send_error(413)
            body = self.rfile.read(n)
            if len(body)!=n:
                return self.send_error(400)
        except ValueError:
            return self.send_error(400)
        origin = HTTPConnection('127.0.0.1',8090,timeout=19)
        try:
            headers = {k:self.headers.get(k,'') for k in ('X-Client-ID','X-Camera-Key')}
            headers['Content-Type']='application/json'
            origin.request('POST',self.path,body,headers)
            resp = origin.getresponse()
            data = resp.read()
            self.send_response(resp.status)
            self.send_header('Content-Type','application/json')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(data)
        except (OSError,HTTPException):
            self.send_error(502)
        finally:
            origin.close()


class Server(ThreadingMixIn,HTTPServer):
    daemon_threads = True
    slots = threading.BoundedSemaphore(12)

    def verify_request(self,request,address):
        return ipaddress.ip_address(address[0]).is_private and self.slots.acquire(False)

    def process_request_thread(self,request,address):
        try:
            super().process_request_thread(request,address)
        finally:
            self.slots.release()

    def handle_error(self,request,address):
        pass


if __name__=='__main__':
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.options |= ssl.OP_NO_TLSv1 | ssl.OP_NO_TLSv1_1
    ctx.load_cert_chain('/etc/yyb-wifi/server.crt','/etc/yyb-wifi/server.key')
    with Server(('0.0.0.0',18443),Handler) as server:
        server.context = ctx
        server.serve_forever()
