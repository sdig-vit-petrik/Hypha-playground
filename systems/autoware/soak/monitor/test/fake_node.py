#!/usr/bin/env python3
"""A process for the tests of soak.py: `fake_node.py <config>`, where the config is JSON: {"mode": ..., ...}. It works in ticks that the test gives over a
unix socket (FAKE_HUB), one for each period of the run, and acknowledges each when its work is done: so nothing depends on how fast the machine is.

  healthy   works, and stops at SIGTERM with exit code 0
  leak      also touches `kb` more memory in each tick, and keeps it
  exit      writes its last words and exits with `code` in tick `at`; a negative code is a signal
  deaf      ignores SIGTERM
  probe     writes the line of soak_probe for each tick, from `line`, with the name of the watched nodes from SOAK_NODES
"""
import json
import os
import signal
import socket
import sys


def main():
    with open(sys.argv[1]) as config_file:
        config = json.load(config_file)
    mode, name = config["mode"], config["name"]
    hub = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    hub.connect(os.environ["FAKE_HUB"])
    signal.signal(signal.SIGTERM, signal.SIG_IGN if mode == "deaf" else lambda *_: os._exit(0))
    print(" ".join(["[INFO] [%s] started" % name] + [os.environ[k] for k in ("FAKE_WORD",) if k in os.environ]), flush=True)
    hub.sendall(json.dumps({"name": name, "pid": os.getpid()}).encode() + b"\n")
    ticks = hub.makefile("r")
    kept = []
    for number, line in enumerate(ticks, 1):
        if mode == "leak":
            kept.append(bytearray(os.urandom(1024) * config["kb"]))
        elif mode == "exit" and number == config["at"]:
            print("[ERROR] [%s] the last words" % name, end="", file=sys.stderr, flush=True)
            if config["code"] < 0:
                os.kill(os.getpid(), -config["code"])
            os._exit(config["code"])
        elif mode == "probe":
            tick = json.loads(line)
            record = dict(config["line"], m=tick["m"], w=tick["w"], dt=tick["dt"])
            record["s"] = {n: [int(tick["dt"]), 0, 0, 0, 0, 0, 0, 0] for n in os.environ["SOAK_NODES"].split(",")}
            with open(os.environ["SOAK_OUT"] + "/probe.jsonl", "a") as out:
                out.write(json.dumps(record) + "\n")
        hub.sendall(b"done\n")
    signal.pause()


if __name__ == "__main__":
    main()
