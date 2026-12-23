import copy
import hashlib
import importlib.util
from pathlib import Path
import tempfile
import unittest
import yaml

spec=importlib.util.spec_from_file_location('site_config',Path(__file__).parents[1]/'tools'/'site_config.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class SiteConfigTest(unittest.TestCase):
    def test_deployment_unknowns_are_listed_and_not_replaced(self):
        path=Path(__file__).parents[1]/'config'/'site.yaml'
        data=yaml.safe_load(path.read_text())
        # Missing-input contract must remain testable after a real calibration.
        data['calibration']['rpy_gimbal_from_imu_deg']=None
        data['calibration']['imu_to_axis_imu_m']=None
        data['bridge']['protocol_approved']=False
        data['map']['metadata_file']=None
        before=copy.deepcopy(data)
        issues=module.audit_site(data,path.parent)
        self.assertEqual(data,before)
        self.assertIn('calibration.rpy_gimbal_from_imu_deg',issues)
        self.assertIn('calibration.imu_to_axis_imu_m',issues)
        self.assertIn('map.metadata_file',issues)
        self.assertIn('bridge.protocol_approved',issues)
        self.assertEqual(data['calibration']['swept_radius_m'],.35)

    def test_actual_map_decode_axis_binary_hash_and_bad_metadata(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);pgm=root/'map.pgm'
            pgm.write_bytes(b'P5\n3 2\n255\n'+bytes([0,255,255,255,255,0]))
            metadata={'image':'map.pgm','resolution':.1,'origin':[1,2,0],
                      'already_inflated':False,'image_sha256':hashlib.sha256(pgm.read_bytes()).hexdigest()}
            meta=root/'map.yaml';meta.write_text(yaml.safe_dump(metadata))
            m=module.load_map(meta)
            self.assertEqual(m['cells'],[255,255,0,0,255,255])
            self.assertEqual((m['width'],m['height']),(3,2))
            metadata['origin'][2]=.1;meta.write_text(yaml.safe_dump(metadata))
            with self.assertRaises(ValueError):module.load_map(meta)
            metadata['origin'][2]=0;metadata['image_sha256']='0'*64;meta.write_text(yaml.safe_dump(metadata))
            with self.assertRaises(ValueError):module.load_map(meta)
            metadata['image_sha256']=hashlib.sha256(pgm.read_bytes()).hexdigest()
            metadata['already_inflated']=True;meta.write_text(yaml.safe_dump(metadata))
            with self.assertRaises(ValueError):module.load_map(meta)
    def test_duplicate_yaml_key_fails(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'site.yaml';p.write_text('map: 1\nmap: 2\n')
            with self.assertRaises(ValueError):module.read_yaml(p)

    def test_nv1_contract_and_clock_pairing(self):
        path=Path(__file__).parents[1]/'config'/'site.yaml'
        base=yaml.safe_load(path.read_text())
        for contract,clock in (('NV1','host_unix_ns'),('NV1_RX_TTL','mcu_rx_mono_us')):
            data=copy.deepcopy(base)
            data['bridge']['firmware_navigation_contract']=contract
            data['timing']['mcu_clock_mapping']=clock
            issues=module.audit_site(data,path.parent)
            self.assertNotIn('bridge.firmware_navigation_contract',issues)
            self.assertNotIn('timing.mcu_clock_mapping',issues)
        for contract,clock in (('NV1','mcu_rx_mono_us'),('NV1_RX_TTL','host_unix_ns')):
            data=copy.deepcopy(base)
            data['bridge']['firmware_navigation_contract']=contract
            data['timing']['mcu_clock_mapping']=clock
            issues=module.audit_site(data,path.parent)
            self.assertNotIn('bridge.firmware_navigation_contract',issues)
            self.assertIn('timing.mcu_clock_mapping',issues)

if __name__=='__main__':unittest.main()
