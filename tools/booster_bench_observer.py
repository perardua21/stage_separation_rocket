"""Read a PlatformIO log; manual events change the local display only."""

import argparse
import re
import select
import sys


CSV = re.compile(r"^(\d+),BOOSTER,([A-Z_]+),([A-Z_]+),")


class Observer:
    def __init__(self, write=print):
        self.write = write
        self.state = None
        self.last_ms = None
        self.last_observed = None
        self.apogee = None
        self.ground = None

    def show(self, state, source):
        if self.state != state:
            self.write(f"[{source}] {self.state or '-'} -> {state}")
            self.state = state

    def observe(self, line):
        match = CSV.match(line.strip())
        if not match:
            return
        ms, actual, reason = match.groups()
        ms = int(ms)
        if (actual == "INIT" and self.last_observed != "INIT"
                and self.last_ms is not None and ms < self.last_ms):
            self.__init__(self.write)
        self.last_ms = ms
        if actual == self.last_observed:
            return
        self.last_observed = actual
        self.write(f"[BOARD] {ms} ms {actual} ({reason})")
        if actual in ("INIT", "SAFE", "ARMED", "LAUNCH"):
            self.show(actual, "OBSERVED")
        elif actual == "COAST":
            self.show("SEPARATING", "MOCK: enter sep")
        elif actual == "APOGEE":
            self.apogee = reason
            self.release_observations()
        elif actual == "GROUND":
            self.ground = reason
            self.release_observations()

    def release_observations(self):
        if self.state == "COAST" and self.apogee is not None:
            self.show("APOGEE", f"OBSERVED: {self.apogee}; enter deploy")
        if self.state == "DEPLOY" and self.ground is not None:
            self.show("GROUND", f"OBSERVED: {self.ground}")

    def command(self, command):
        if command == "sep" and self.state == "SEPARATING":
            self.show("COAST", "MOCK ONLY")
            self.release_observations()
        elif command == "deploy" and self.state == "APOGEE":
            self.show("DEPLOY", "MOCK ONLY")
            self.release_observations()
        elif command == "status":
            self.write(f"board={self.last_observed or '-'}, display={self.state or '-'}")
        elif command in ("sep", "deploy"):
            self.write(f"Ignored {command} in {self.state or '-'}")
        elif command:
            self.write("Commands: sep | deploy | status | quit")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", help="path printed by the PlatformIO log2file filter")
    args = parser.parse_args()
    observer = Observer(lambda msg: print(msg, flush=True))
    with open(args.log, encoding="utf-8", errors="replace") as log:
        print("Read-only observer. Local commands: sep | deploy | status | quit")
        try:
            while True:
                for _ in range(256):
                    pos = log.tell()
                    line = log.readline()
                    if not line.endswith("\n"):
                        log.seek(pos)
                        break
                    observer.observe(line)
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    line = sys.stdin.readline()
                    if not line or line.strip() == "quit":
                        return
                    observer.command(line.strip())
        except KeyboardInterrupt:
            return


if __name__ == "__main__":
    main()
