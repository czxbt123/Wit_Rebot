"""The generic task CLI requires explicit opt-in for a live camera and arm."""
import argparse
import sys

from WIT_tasks.pick import cli


def main(argv):
    parser = argparse.ArgumentParser(description="使用编号任务复算、仿真或现场抓取")
    parser.add_argument("demo", type=int, choices=(14, 16, 17, 18))
    number = parser.parse_args(argv[:1]).demo
    options = argv[1:]
    if not any(a == "--live" or a.split("=")[0] == "--backend" for a in options):
        options = ["--backend", "preview", *options]
    return cli(number, options)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
