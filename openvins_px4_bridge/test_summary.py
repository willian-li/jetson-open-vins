import unittest,subprocess,tempfile,json,sys
from pathlib import Path

class Report(unittest.TestCase):
    def test_lock_time_not_counted(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'reports'
            p.mkdir()
            log=p/'run.log'
            log.write_text(''.join('REPORT '+json.dumps(dict(now=t,rx=r,pos=[0]*3,quat=[1,0,0,0],quality=80,fmu=False))+'\n' for t,r in [(1,10),(2,40),(3,70),(6,70)]))
            subprocess.run([sys.executable,str(Path(__file__).with_name('summarize.py')),str(log)],cwd=d,check=True,stdout=subprocess.PIPE)
            self.assertEqual(json.loads((p/'live.json').read_text())['receiver_hz'],30)
