# Manufacturer specification cross-check

Official source:
https://www.mindvision.com.cn/wp-content/uploads/2023/12/MV-QR-CP-19-0026-MV-SUA133GC-M-A1.pdf

The manufacturer-hosted MV-SUA133GC/GM specification lists USB3.0 as its data
interface and USB3Vision1.0 / GenICam as its vision protocol. Manufacturer product
listing also places MV-SUA133GC/M in the USB3.0 area-scan family:
https://www.mindvision.ltd/en/Area-Scan-Camera/USB-3-0-Industrial-camera.html

The official PDF was downloaded and hashed (datasheet_origin.json). Interface
fields were verified in online indexed manufacturer PDF text. Local pdftotext
is unavailable; no dependency was installed merely to re-extract the document.
No claim that this unit achieves the manufacturer's maximum FPS is made.

Conclusion: the model supports USB3; current -52 U3V control communication errors
are not evidence of a USB2-only model. Whether the failure is SDK compatibility,
controller/cable/power, camera state or firmware is not isolated. Four UVC/MJPEG
camera success does not validate the independent MindVision USB3Vision protocol
path. No driver code was modified on this basis.
