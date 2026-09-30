import importlib.util,sys,tempfile,json,hashlib,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('flasher',root/'flash_s3.py');f=importlib.util.module_from_spec(spec);spec.loader.exec_module(f)
class FlashTests(unittest.TestCase):
 def setUp(self):self.ports=[SimpleNamespace(device='COM7',description='ESP32-S3')]
 def test_number(self):self.assertEqual('COM7',f.choose_port(self.ports,'1'))
 def test_name(self):self.assertEqual('COM7',f.choose_port(self.ports,'com7'))
 def test_bad_ports(self):
  for s in ['0','2','COM9','COM7 & erase_flash']:
   with self.assertRaises(ValueError):f.choose_port(self.ports,s)
 def test_cancel_does_not_open_port(self):
  with patch.object(f,'ports',return_value=self.ports),patch('builtins.input',return_value='NO'),patch.object(f,'run') as run:
   self.assertEqual(0,f.main(['--port','COM7']));run.assert_not_called()
 def test_dry_run_does_not_open_port(self):
  with patch.object(f,'run') as run:self.assertEqual(0,f.main(['--dry-run']));run.assert_not_called()
 def test_bad_hash(self):
  with tempfile.TemporaryDirectory() as t:
   p=Path(t);(p/'firmware').mkdir();(p/'firmware/x.bin').write_bytes(b'bad')
   (p/'firmware/manifest.json').write_text(json.dumps({'images':[{'file':'x.bin','sha256':'wrong','offset':'0x0'}]}))
   with patch.object(f,'ROOT',p),self.assertRaises(ValueError):f.verified_images()
 def test_chip_failure_stops_before_backup_or_write(self):
  with tempfile.TemporaryDirectory() as t,patch.object(f,'ROOT',Path(t)),patch.object(f,'verified_images',return_value=['0x0','file.bin']),patch.object(f,'ports',return_value=self.ports),patch('builtins.input',return_value='FLASH COM7'),patch.object(f,'run',side_effect=RuntimeError('wrong chip')) as run:
   with self.assertRaises(RuntimeError):f.main(['--port','COM7'])
   self.assertEqual(1,run.call_count)
 def test_small_flash_stops(self):
  with tempfile.TemporaryDirectory() as t,patch.object(f,'ROOT',Path(t)),patch.object(f,'verified_images',return_value=['0x0','file.bin']),patch.object(f,'ports',return_value=self.ports),patch('builtins.input',return_value='FLASH COM7'),patch.object(f,'run',return_value='Detected flash size: 4MB') as run:
   with self.assertRaises(RuntimeError):f.main(['--port','COM7'])
   self.assertEqual(1,run.call_count)
 def test_missing_backup_stops_before_write(self):
  with tempfile.TemporaryDirectory() as t,patch.object(f,'ROOT',Path(t)),patch.object(f,'verified_images',return_value=['0x0','file.bin']),patch.object(f,'ports',return_value=self.ports),patch('builtins.input',return_value='FLASH COM7'),patch.object(f,'run',return_value='Detected flash size: 8MB') as run:
   with self.assertRaises(RuntimeError):f.main(['--port','COM7'])
   self.assertEqual(2,run.call_count)
 def test_success_order_no_erase(self):
  with tempfile.TemporaryDirectory() as t,patch.object(f,'ROOT',Path(t)),patch.object(f,'verified_images',return_value=['0x0','file.bin']),patch.object(f,'ports',return_value=self.ports),patch('builtins.input',return_value='FLASH COM7'):
   calls=[]
   def fake(cmd,log):
    calls.append(cmd)
    if 'read_flash' in cmd:Path(cmd[-1]).write_bytes(bytes(8*1024*1024))
    return 'Detected flash size: 8MB'
   with patch.object(f,'run',side_effect=fake):self.assertEqual(0,f.main(['--port','COM7']))
   self.assertEqual(3,len(calls));self.assertIn('write_flash',calls[-1]);self.assertFalse(any('erase_flash' in c for c in calls))
unittest.main(verbosity=2)
