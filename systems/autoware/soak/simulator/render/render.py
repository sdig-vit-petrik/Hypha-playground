#!/usr/bin/env python3
"""Renders the pictures of the cameras for one round of the city, which soak_cameras then sends round after round. Python 3.8, standard library.

    render.py --out <dir>                 all pictures: 3600 of 1280 x 720, 0.7 GB
    render.py --out <dir> --every 100     only the pictures of each 100th beat, to look at: soak_cameras refuses such a folder

It needs a computer with a GPU and Chrome or Chromium, and autoware_soak_scene (a target of the soak build) on PATH or as --scene-tool. The computer
that does the soak run needs none of it: copy the folder there. The first run downloads three.js (MIT licence, 4.5 MB) from registry.npmjs.org.

The page (index.html) runs in a Chrome of its own, without a window and with a new profile, and talks to this script on 127.0.0.1 only.
"""
import argparse
import hashlib
import http.server
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
THREE_VERSION = "0.188.0"
THREE_URL = "https://registry.npmjs.org/three/-/three-%s.tgz" % THREE_VERSION
THREE_SHA256 = "6a831e501974e52888e996ef7f02dd6e4d964e469717f3171249a14049d8b8d9"
THREE_FILES = ("three.module.js", "three.core.js")
CHROMES = ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")
TYPES = {".html": "text/html", ".js": "text/javascript"}
PICTURE = re.compile(r"/picture/([A-Za-z0-9_-]+_[0-9]{5}\.jpg)\Z")
SILENCE_S = 120                                       # without a picture for so long, the page is taken for dead


class Failed(Exception):
    """No pictures, or not all of them."""


def three():
    """The files of three.js, from .upstream/ or, the first time, from the network."""
    archive = ROOT / ".upstream" / "three" / ("three-%s.tgz" % THREE_VERSION)
    if archive.is_file():
        data = archive.read_bytes()
    else:
        print("render.py: downloading %s" % THREE_URL)
        with urllib.request.urlopen(THREE_URL, timeout=60) as answer:
            data = answer.read()
    if hashlib.sha256(data).hexdigest() != THREE_SHA256:
        raise Failed("three.js %s does not have the sha-256 %s" % (THREE_VERSION, THREE_SHA256))
    if not archive.is_file():
        archive.parent.mkdir(parents=True, exist_ok=True)
        archive.write_bytes(data)
    with tarfile.open(fileobj=io.BytesIO(data)) as files:
        return {name: files.extractfile("package/build/" + name).read() for name in THREE_FILES}


class Studio(http.server.ThreadingHTTPServer):
    """Gives the page its files, and takes the pictures."""
    daemon_threads = True

    def __init__(self, scene, out):
        super().__init__(("127.0.0.1", 0), Handler)
        self.out = out
        self.files = {"/scene.json": ("application/json", scene)}
        self.files.update(("/three/" + name, ("text/javascript", data)) for name, data in three().items())
        self.files.update(("/" + path.name, (TYPES[path.suffix], path.read_bytes())) for path in HERE.iterdir() if path.suffix in TYPES)
        self.pictures = 0
        self.lock = threading.Lock()
        self.changed = time.monotonic()
        self.end = threading.Event()
        self.failure = None

    def finish(self, failure=None):
        self.failure = self.failure or failure
        self.end.set()


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def answer(self, status, kind="text/plain", data=b""):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        found = self.server.files.get(self.path.split("?")[0])
        self.answer(200, *found) if found else self.answer(404)

    def do_POST(self):
        data = self.rfile.read(int(self.headers["Content-Length"]))
        picture = PICTURE.match(self.path)
        if picture and data:
            try:
                (self.server.out / picture.group(1)).write_bytes(data)
            except OSError as error:
                self.server.finish(str(error))
                return self.answer(500)
            with self.server.lock:
                self.server.pictures += 1
                self.server.changed = time.monotonic()
        elif self.path == "/done":
            self.server.finish()
        else:
            self.server.finish("the page: %s" % (data[:2000].decode("utf-8", "replace") or self.path))
        return self.answer(200)

    def log_message(self, *_):
        pass


def render(chrome, scene, out, every):
    """@return the number of pictures"""
    studio = Studio(scene, out)
    threading.Thread(target=studio.serve_forever, daemon=True).start()
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) if sys.version_info >= (3, 10) else tempfile.TemporaryDirectory() as profile:
        command = [chrome, "--headless=new", "--no-first-run", "--no-default-browser-check", "--disable-extensions", "--ignore-gpu-blocklist",
                   "--user-data-dir=" + profile, "http://127.0.0.1:%d/index.html?every=%d" % (studio.server_address[1], every)]
        if sys.platform == "darwin":
            command.insert(1, "--use-angle=metal")
        browser = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            shown = time.monotonic()
            while not studio.end.wait(1):
                if browser.poll() is not None:
                    raise Failed("Chrome ended with code %s" % browser.returncode)
                if time.monotonic() - studio.changed > SILENCE_S:
                    raise Failed("no picture for %d s" % SILENCE_S)
                if time.monotonic() - shown > 30:
                    shown = time.monotonic()
                    print("render.py: %d pictures" % studio.pictures, flush=True)
        finally:
            browser.terminate()
            browser.wait(30)
            studio.shutdown()
    if studio.failure:
        raise Failed(studio.failure)
    return studio.pictures


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True, type=Path, help="a new or empty directory")
    parser.add_argument("--config", type=Path, default=HERE.parent / "config" / "soak_cameras.toml", help="the parameter file of soak_cameras")
    parser.add_argument("--scene-tool", default="autoware_soak_scene")
    parser.add_argument("--chrome", help="default: the first found of %s" % ", ".join(CHROMES))
    parser.add_argument("--every", type=int, default=1)
    args = parser.parse_args()
    try:
        tool = shutil.which(args.scene_tool)
        chrome = args.chrome or next(filter(None, map(shutil.which, CHROMES)), None)
        if tool is None or chrome is None:
            raise Failed("no %s" % ("Chrome: give --chrome" if tool else "autoware_soak_scene: build the target, and give --scene-tool"))
        if args.every < 1 or (args.out.exists() and any(args.out.iterdir())):
            raise Failed("--every starts from 1, and --out is a new or empty directory")
        args.out.mkdir(parents=True, exist_ok=True)
        scene = subprocess.run([tool, str(args.config)], check=True, stdout=subprocess.PIPE).stdout
        city = json.loads(scene)
        began = time.monotonic()
        count = render(chrome, scene, args.out, args.every)
        wanted = len(range(0, len(city["beats"]), args.every)) * len(city["cameras"])
        if count != wanted:
            raise Failed("%d pictures, not %d" % (count, wanted))
        if args.every == 1:
            (args.out / "scene.txt").write_text(city["id"] + "\n")  # last: with it the folder is complete
    except (Failed, OSError, subprocess.CalledProcessError) as error:
        print("render.py: %s" % error, file=sys.stderr)
        return 1
    size = sum(os.path.getsize(path) for path in args.out.iterdir())
    print("render.py: %d pictures in %s, %.2f GB, %.0f s" % (count, args.out, size / 1e9, time.monotonic() - began))
    return 0


if __name__ == "__main__":
    sys.exit(main())
