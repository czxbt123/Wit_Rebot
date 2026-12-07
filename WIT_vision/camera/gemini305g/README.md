# Gemini 305g tools

This directory keeps the Orbbec SDK v2 toolchain separate from the legacy
Gemini Pro Plus SDK v1 backend. The detected Gemini 305g USB ID is `2bc5:0842`.

The local, ignored installation is Orbbec SDK and Viewer v2.10.6 under
`vendor/OrbbecSDK_v2.10.6/`. Launch the viewer with:

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/camera/gemini305g"
./Wit_Rebot_launch_orbbec_viewer.sh
```

If the viewer cannot open the camera, install the bundled udev rule once and
then reconnect the camera:

```bash
sudo install -m 0644 \
  vendor/OrbbecSDK_v2.10.6/shared/99-obsensor-libusb.rules \
  /etc/udev/rules.d/99-obsensor-libusb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

Do not update camera firmware merely for testing. The SDK documentation lists
firmware 1.0.70 as the minimum for Gemini 305g.
