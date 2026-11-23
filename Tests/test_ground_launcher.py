import contextlib
from concurrent.futures import Future
import io
from http.server import HTTPServer
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch
from urllib.request import urlopen


LAUNCHER = Path(__file__).resolve().parents[1] / "Ground Station" / "serve.py"


class OneRequestServer(HTTPServer):
    def serve_forever(self):
        self.timeout = 4
        self.handle_request()


class LauncherTest(unittest.TestCase):
    def test_browser_can_wait_for_dashboard_response(self):
        response = Future()

        def open_browser(url):
            try:
                with urlopen(url, timeout=2) as page:
                    response.set_result(page.read())
            except Exception as error:
                response.set_exception(error)
            return True

        with (
            patch.object(sys, "argv", [str(LAUNCHER), "--port", "0"]),
            patch("http.server.ThreadingHTTPServer", OneRequestServer),
            patch("webbrowser.open", side_effect=open_browser),
            contextlib.redirect_stdout(io.StringIO()),
            contextlib.redirect_stderr(io.StringIO()),
        ):
            runpy.run_path(str(LAUNCHER), run_name="__main__")
            self.assertEqual(response.result(timeout=4), LAUNCHER.with_name("index.html").read_bytes())


if __name__ == "__main__":
    unittest.main()
