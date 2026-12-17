"""Provision the selected SDK without opening a camera or changing calibration."""
import sys

from setup import ROOT, Setup

sys.path.insert(0, str(ROOT))
from WIT_commissioning.common.camera_selection import selected_ht_camera


def main():
    camera = selected_ht_camera()
    setup = Setup()
    if camera.model == "gemini_pro_plus" and "--check" not in sys.argv:
        vendor = camera.root / "vendor"
        sdk = vendor / "pyorbbecsdk"
        setup.run("git", "submodule", "update", "--init", "--recursive", "--",
                  vendor / "OrbbecSDK", sdk)
        py = camera.root / "env/bin/python"
        setup.env(py, camera.root)
        setup.run("cmake", "-S", sdk, "-B", sdk / "build",
                  f"-DPython3_EXECUTABLE={py}", f"-DCMAKE_PREFIX_PATH={camera.root}/env")
        setup.run("cmake", "--build", sdk / "build", "--target", "install", "--parallel", "2")
    module = "pyrealsense2" if camera.model == "realsense_d405" else "pyorbbecsdk"
    setup.run("bash", camera.root / "Wit_Rebot_run.sh", "-c",
              f"import {module}, cv2; assert hasattr(cv2.aruco, 'CharucoBoard')")
    print("SDK 导入通过", camera.model)


if __name__ == "__main__":
    main()
