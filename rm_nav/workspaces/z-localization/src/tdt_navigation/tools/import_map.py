#!/usr/bin/env python3
"""Normalize a ROS trinary map for planning; never change the source map."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import yaml
from site_config import read_yaml, finite

def normalize(source, destination):
    source=Path(source).resolve();destination=Path(destination)
    if destination.exists():raise ValueError('destination exists; refuse overwrite')
    meta=read_yaml(source)
    if meta.get('mode','trinary')!='trinary':raise ValueError('only trinary source maps supported')
    res=meta['resolution'];origin=meta['origin']
    if not finite(res) or res<=0 or len(origin)!=3 or not all(map(finite,origin)) or origin[2]!=0:
        raise ValueError('invalid map geometry')
    free=meta['free_thresh'];occupied=meta['occupied_thresh'];negate=meta['negate']
    if not finite(free) or not finite(occupied) or not 0<=free<occupied<=1 or negate not in (0,1):
        raise ValueError('invalid occupancy thresholds')
    image=(source.parent/meta['image']).resolve();raw=image.read_bytes()
    pixels=cv2.imdecode(np.frombuffer(raw,dtype=np.uint8),cv2.IMREAD_UNCHANGED)
    if pixels is None or pixels.ndim!=2 or pixels.dtype!=np.uint8 or pixels.size>1000000:
        raise ValueError('require uint8 grayscale image, at most 1000000 cells')
    probability=pixels.astype(float)/255 if negate else (255-pixels.astype(float))/255
    # Unknown and occupied are both blocked; no vehicle inflation here.
    binary=np.where(probability<free,255,0).astype(np.uint8)
    destination.mkdir(parents=True)
    output=destination/'map.pgm'
    if not cv2.imwrite(str(output),binary):raise OSError('map write failed')
    result=dict(image='map.pgm',frame='map',resolution=res,origin=origin,already_inflated=False,
                image_sha256=hashlib.sha256(output.read_bytes()).hexdigest())
    (destination/'map.yaml').write_text(yaml.safe_dump(result,sort_keys=False))
    provenance=dict(source_metadata_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    source_image_sha256=hashlib.sha256(raw).hexdigest(),source_name=source.name,
                    semantics='planning projection; not a scan map or measured localization alignment',
                    unknown_is_blocked=True,source_unchanged=True)
    (destination/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    return result
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('source');parser.add_argument('destination')
    args=parser.parse_args();print(json.dumps(normalize(args.source,args.destination),indent=2))
