"""Install the ros-infrastructure Jammy apt source package for a fresh Ubuntu host."""
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from urllib.request import urlopen


def main():
    repo = "ros-infrastructure/ros-apt-source"
    with urlopen(f"https://api.github.com/repos/{repo}/releases/latest", timeout=45) as stream:
        release = json.load(stream)
    name = f"ros2-apt-source_{release['tag_name']}.jammy_all.deb"
    asset = next((a for a in release["assets"] if a["name"] == name), None)
    if not asset or not (asset.get("digest") or "").startswith("sha256:"):
        raise RuntimeError(f"找不到带校验值的 ROS 2 软件源包 {name}")
    with tempfile.TemporaryDirectory() as tmp:
        deb = Path(tmp) / name
        subprocess.run(["curl", "-fL", "--retry", "3", asset["browser_download_url"], "-o", deb], check=True)
        if "sha256:" + hashlib.sha256(deb.read_bytes()).hexdigest() != asset["digest"]:
            raise ValueError("ROS 2 软件源 SHA256 校验失败")
        subprocess.run(["sudo", "dpkg", "-i", deb], check=True)


if __name__ == "__main__":
    main()
