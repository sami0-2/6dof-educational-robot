"""Serve 03_Software over http like `python -m http.server`, and save the video frames
that js/recorder.js POSTs: POST /save/<name>--<file> -> <outdir>/<name>/<file>.

Usage (from 03_Software):  python web_sim/tools/capture_server.py <outdir> [port]
Then open http://localhost:8766/web_sim/ and run js/recorder.js from the console
(see web_sim/README.md, "Recording videos").
"""
import functools
import http.server
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))   # 03_Software


class Handler(http.server.SimpleHTTPRequestHandler):
    outdir = '.'

    def do_POST(self):
        m = re.fullmatch(r'/save/([\w.-]+)--([\w.-]+\.jpg)', self.path)
        if not m:
            self.send_error(404)
            return
        folder = os.path.join(self.outdir, m.group(1))
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, m.group(2)), 'wb') as f:
            f.write(self.rfile.read(int(self.headers['Content-Length'])))
        self.send_response(204)
        self.end_headers()

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    Handler.outdir = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else 'frames')
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8766
    print(f'Serving {ROOT} on http://localhost:{port}/web_sim/, frames to {Handler.outdir}')
    http.server.ThreadingHTTPServer(('127.0.0.1', port),
                                    functools.partial(Handler, directory=ROOT)).serve_forever()
