# Numbered USB cameras

Numbering is assigned interactively in physical insertion order. Rules then bind
that number to the observed USB port path, not to future insertion order.
These DECXIN cameras report the same serial `YHTek`; exchanging their ports also
exchanges their numbers. Only the capture node (index 0) receives the alias.

| Label | Device alias | USB device path | Status |
|---|---|---|---|
| 相机1 (左前 `front_left`) | `/dev/camera1` | `5-1.1` (`platform-xhci-hcd.4.auto-usb-0:1.1:1.0`) | Clockwise 1st insertion |
| 相机2 (右前 `front_right`) | `/dev/camera2` | `5-1.2` (`platform-xhci-hcd.4.auto-usb-0:1.2:1.0`) | Clockwise 2nd insertion |
| 相机3 (右后 `back_right`) | `/dev/camera3` | `5-1.3` (`platform-xhci-hcd.4.auto-usb-0:1.3:1.0`) | Clockwise 3rd insertion |
| 相机4 (左后 `back_left`) | `/dev/camera4` | `5-1.4` (`platform-xhci-hcd.4.auto-usb-0:1.4:1.0`) | Clockwise 4th insertion |

Install the rule copy in `/etc/udev/rules.d/99-sp-vision-cameras.rules`, reload
rules with `sudo udevadm control --reload-rules`, and trigger only the registered
video devices. This does not change camera modes, permissions or capture software.
The older `/dev/cuadc_camera` alias is shared by identical cameras and is not an
individual camera identifier; this rule does not remove or modify that alias.

## MindVision industrial camera

`70-sp-vision-mindvision.rules` maps the observed SUA133GC, USB ID `f622:d132`,
serial `041062620116`, to `/dev/mindvision_camera`. This is a USB device symlink
(currently `/dev/bus/usb/006/002`), not a V4L2 video device. It follows the serial
across port changes, unlike the four identical DECXIN cameras above. Group video,
mode 0660 and local-session uaccess apply; no world-writable device permission.

The current Tongji `io::Camera -> io::MindVision -> MVSDK` backend selects the
configured YAML `serial` explicitly. The alias identifies the same USB device;
the SDK does not open it as a video path. The previous backend used SDK-first
selection and `vid_pid` only for USB reset; it has now been replaced. Historical
behavior and failed tests are preserved under test_results/.

Installed and reloaded on the board, matching alias/serial verified. Persistence
across physical reconnect and reboot has not yet been exercised. Preserve
`99-sp-vision-cameras.rules` for the separate four UVC cameras.
