"""Synthetic geometry tests only; no fixture is a measured OAK calibration."""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("oak_extrinsics",ROOT/"tools/prepare_oak_extrinsics.py")
tool=importlib.util.module_from_spec(spec);spec.loader.exec_module(tool)

def report():
    zero={"rotationMatrix":[[0]*3]*3,"translation":dict(x=0,y=0,z=0),"toCameraSocket":-1}
    def extr(t,target):return dict(rotationMatrix=[[1,0,0],[0,1,0],[0,0,1]],translation=dict(zip("xyz",t)),toCameraSocket=target)
    e=dict(productName="OAK-D-PRO-FF",boardName="DM9098",boardRev="R8M2E8",boardConf="IR-C21M08-00",
           hardwareConf="F1-FV00-BC000",boardOptions=1048580,version=7,imuExtrinsics=zero,
           cameraData=[[0,dict(extrinsics=zero)],[1,dict(extrinsics=extr([-7.5,0,0],2))],[2,dict(extrinsics=extr([3.75,0,0],0))]],
           stereoRectificationData=dict(leftCameraSocket=1,rightCameraSocket=2))
    ok=lambda v:dict(ok=True,value=v)
    return dict(schema="oak-runtime-calibration-v1",mxid=ok("SYNTHETIC-UNIT"),connected_imu=ok("BNO086"),
                geometry=dict(width=640,height=400,primary_camera="CAM_B",Rrect_left=[[1,0,0],[0,1,0],[0,0,1]],
                              Rrect_right=[[1,0,0],[0,1,0],[0,0,1]],raw_imu_to_vins=[0,2**-.5,0,-2**-.5]),
                eeprom_areas=dict(user=dict(ok=True,eeprom=ok(e)),factory=dict(ok=False,error="synthetic unavailable")))

class CalibrationTests(unittest.TestCase):
    def test_design_both_sensors_and_baseline(self):
        for name,expected in [("BNO086",[.002,-.00079,.075448]),("BMI270",[.002,-.002314,.06935])]:
            r=report();r['connected_imu']['value']=name
            matrices,audit=tool.derive(r,"board-spec")
            self.assertTrue(audit['verification_required']);self.assertTrue(audit['body_from_imu_review_required'])
            for a,b in zip([row[3] for row in matrices[0][:3]],expected):self.assertAlmostEqual(a,b,places=9)
            relative=tool.multiply(tool.inverse(matrices[1]),matrices[0])
            self.assertAlmostEqual(relative[0][3],-.075,places=9)
            for i in range(3):
                for j in range(3):self.assertAlmostEqual(relative[i][j],float(i==j),places=9)
    def test_rectified_observation_direction(self):
        r=report();r['geometry']['Rrect_left']=[[0,-1,0],[1,0,0],[0,0,1]]
        a,_=tool.derive(report(),"board-spec");b,_=tool.derive(r,"board-spec")
        # Same physical camera point, expressed in rotated camera coordinates.
        raw=[[.2],[.1],[2.],[1.]];rect=tool.multiply(tool.transform(r['geometry']['Rrect_left'],[0,0,0]),raw)
        x=tool.multiply(a[0],raw);y=tool.multiply(b[0],rect)
        for i in range(4):self.assertAlmostEqual(x[i][0],y[i][0],places=9)
    def test_missing_anchor_or_identity_refused(self):
        with self.assertRaises(ValueError):tool.derive(report(),"user")
        for key,value in [('connected_imu',dict(ok=False)),('mxid',dict(ok=True,value=''))]:
            r=report();r[key]=value
            with self.assertRaises(ValueError):tool.derive(r,"board-spec")
        r=report();r['eeprom_areas']['user']['eeprom']['value']['boardRev']='OTHER'
        with self.assertRaises(ValueError):tool.derive(r,"board-spec")
    def test_invalid_rotation_refused(self):
        r=report();r['geometry']['Rrect_left']=[[0]*3]*3
        with self.assertRaises(ValueError):tool.derive(r,"board-spec")
        invalid=tool.identity();invalid[3][0]=float('nan')
        with self.assertRaises(ValueError):tool.validate(invalid)
    def test_actual_sdk_chain_and_factory_mismatch(self):
        r=report();e=r['eeprom_areas']['user']['eeprom']['value']
        e['imuExtrinsics']=dict(rotationMatrix=[[1,0,0],[0,-1,0],[0,0,-1]],translation=dict(x=3.7948,y=.079,z=-.2),toCameraSocket=0)
        area=r['eeprom_areas']['user'];area['transforms']={}
        for n,socket in [('B',1),('C',2)]:
            t=tool.multiply(tool.camera_transform(e,0,socket),tool.transform(e['imuExtrinsics']['rotationMatrix'],[3.7948,.079,-.2]))
            area['transforms']['CAM_'+n]={'stored_translation':{'imu_to_camera':dict(ok=True,value=t)}}
        actual,_=tool.derive(r,'user');design,_=tool.derive(r,'board-spec');self.assertEqual(actual,design)
        r['connected_imu']={'ok':False,'error':'identity not collected'}
        self.assertEqual(tool.derive(r,'user')[0],actual) # no chip guessing needed for stored transform
        r['eeprom_areas']['factory']=copy.deepcopy(area)
        r['eeprom_areas']['factory']['eeprom']['value']['cameraData'].reverse()
        tool.derive(r,'factory')
        dict(r['eeprom_areas']['factory']['eeprom']['value']['cameraData'])[1]['extrinsics']['translation']['x']=-7.6
        with self.assertRaises(ValueError):tool.derive(r,'factory')
    def test_reported_sdk_direction_checked(self):
        r=report();r['connected_imu']={'ok':False}
        anchor=tool.transform([[1,0,0],[0,-1,0],[0,0,-1]],[-3.7948,-.079,0])
        e=r['eeprom_areas']['user']['eeprom']['value']
        r['reported_sdk_transforms']={'CAM_'+name:tool.multiply(tool.camera_transform(e,0,socket),anchor) for socket,name in enumerate('ABC')}
        matrices,audit=tool.derive(r,'sdk-report')
        self.assertIsNone(audit['imu']);self.assertTrue(audit['verification_required'])
        self.assertAlmostEqual(tool.multiply(tool.inverse(matrices[1]),matrices[0])[0][3],-.075,places=8)
        r['reported_sdk_transforms']['CAM_B'][0][3]+=1
        with self.assertRaises(ValueError):tool.derive(r,'sdk-report')
    def test_cli_preserves_template_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);input_file=p/'runtime.json';input_file.write_text(json.dumps(report()))
            template=p/'active.yaml';original=(ROOT/'oak_d.yaml').read_bytes();template.write_bytes(original)
            output=p/'candidate.yaml';cmd=[sys.executable,str(ROOT/'tools/prepare_oak_extrinsics.py'),'--report',str(input_file),'--template',str(template),'--output',str(output),'--source','board-spec']
            subprocess.run(cmd,check=True,stdout=subprocess.PIPE)
            self.assertEqual(template.read_bytes(),original)
            self.assertIn('estimate_td: 0',output.read_text())
            self.assertIn('estimate_extrinsic: 0',output.read_text())
            created=output.read_bytes();self.assertNotEqual(created,original)
            self.assertNotEqual(subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.PIPE).returncode,0)
            self.assertEqual(output.read_bytes(),created)

if __name__=='__main__':unittest.main()
