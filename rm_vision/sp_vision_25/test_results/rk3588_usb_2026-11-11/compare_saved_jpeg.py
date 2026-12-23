import json
from pathlib import Path
import cv2
import numpy as np

root=Path(__file__).resolve().parent/'handshake'/'four_payload512_130s'
result=[]
for port in range(1,5):
    software=cv2.imread(str(root/f'port{port}.png'))
    hardware=cv2.imread(str(root/f'port{port}_mpp.png'))
    if software is None or hardware is None or software.shape!=hardware.shape:
        raise RuntimeError(f'port{port}: missing or mismatched image')
    error=np.abs(software.astype(np.int16)-hardware.astype(np.int16))
    result.append({'port':port,'width':int(software.shape[1]),'height':int(software.shape[0]),
        'MAE':float(error.mean()),'max_absolute_error':int(error.max()),
        'BGR_channel_MAE':error.mean((0,1)).tolist(),
        'software_BGR_mean':software.mean((0,1)).tolist(),
        'MPP_BGR_mean':hardware.mean((0,1)).tolist()})
(root/'same_jpeg_software_mpp.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result))
