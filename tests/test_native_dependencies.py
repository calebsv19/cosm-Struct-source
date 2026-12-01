"""Exercise actual multi-TU graphs and failure preservation through the native adapter."""
from pathlib import Path
import json, subprocess, tempfile, unittest
ROOT=Path(__file__).resolve().parents[1]
class NativeDependencies(unittest.TestCase):
 def test_multi_source_and_failure(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp)
   for name,text in {'a.h':'#define A 17\n','b.h':'#define B 17\n','a.c':'#include "a.h"\nint f(void){return A;}\n','b.c':'#include "b.h"\nint f(void);int main(void){return f()!=B;}\n'}.items():(p/name).write_text(text)
   out=p/'program';cmd=['python3',str(ROOT/'tools/host_compile.py'),'--','clang',str(p/'a.c'),str(p/'b.c'),'-o',str(out)]
   subprocess.run(cmd,check=True);subprocess.run([str(out)],check=True)
   inputs=json.loads(Path(str(out)+'.inputs.json').read_text())['dependencies']
   self.assertTrue(all(str(p/n) in inputs for n in ['a.c','b.c','a.h','b.h']))
   paths=[out,Path(str(out)+'.d'),Path(str(out)+'.inputs.json')];before=[x.read_bytes() for x in paths]
   (p/'b.c').write_text('#error deliberate failure\n')
   self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
   self.assertEqual(before,[x.read_bytes() for x in paths])
   (p/'b.c').write_text('#include "b.h"\nint f(void);int main(void){return f()!=B;}\n')
   subprocess.run(cmd,check=True);subprocess.run([str(out)],check=True)
if __name__=='__main__':unittest.main()
