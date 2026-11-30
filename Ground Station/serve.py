"""Serve the offline dashboard on this laptop's loopback interface."""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from urllib.parse import urlsplit
import webbrowser

ASSET_DIRECTORY = Path(__file__).resolve().parent
PUBLIC_PATHS = {"/"} | {
    "/" + name for name in (ASSET_DIRECTORY / "dashboard-assets.txt").read_text(encoding="utf-8").splitlines()
    if name
}

class Assets(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".mjs": "text/javascript"}
    def send_head(self):
        if urlsplit(self.path).path not in PUBLIC_PATHS:
            self.send_error(404)
            return None
        return super().send_head()

    def end_headers(self):
        if urlsplit(self.path).path == "/simulator.html":
            self.send_header("Permissions-Policy", "serial=(), usb=(), hid=()")
            self.send_header("Content-Security-Policy",
                             "default-src 'none'; script-src 'self'; style-src 'self'; "
                             "connect-src 'none'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'")
        super().end_headers()

    def list_directory(self, path):
        self.send_error(404)
        return None

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    handler = partial(Assets, directory=str(ASSET_DIRECTORY))
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(url, flush=True)
        if not args.no_browser:
            # Some browser launchers wait for their window to close.
            Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
