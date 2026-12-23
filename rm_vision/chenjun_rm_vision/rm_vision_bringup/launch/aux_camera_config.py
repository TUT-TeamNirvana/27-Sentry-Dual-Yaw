"""Four CUADC usb_cam instances, preserving the configured capture resolution."""
import math

CAMERAS = ('front', 'left', 'rear', 'right')


def camera_specs(config):
    specs = []
    devices = set()
    for camera in CAMERAS:
        try:
            p = config[f'/search_{camera}']['ros__parameters']
            device, width, height, fps = p['device'], p['width'], p['height'], p['fps']
        except (KeyError, TypeError) as error:
            raise ValueError(f'Missing auxiliary camera configuration: {camera}') from error
        if (not isinstance(device, str) or not device or device in devices
                or not isinstance(width, int) or width <= 0
                or not isinstance(height, int) or height <= 0
                or not isinstance(fps, (float, int)) or not math.isfinite(fps) or fps <= 0):
            raise ValueError(f'Invalid or duplicate camera configuration: {camera}')
        devices.add(device)
        namespace = f'/aux/{camera}'
        specs.append({
            'camera': camera, 'namespace': namespace, 'topic': namespace + '/image_raw/compressed',
            'parameters': {
                'video_device': device, 'camera_name': 'aux_' + camera,
                'frame_id': f'aux_{camera}_optical_frame',
                'image_width': width, 'image_height': height, 'framerate': float(fps),
                'io_method': 'mmap', 'pixel_format': 'raw_mjpeg',
                'camera_info_url': '', 'brightness': -1, 'gain': -1,
            },
        })
    return specs
