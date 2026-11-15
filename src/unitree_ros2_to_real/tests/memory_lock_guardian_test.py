"""Independent /proc evidence, including lost/partial memory-lock coverage."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('guardian_memory',Path(__file__).resolve().parents[1]/'scripts/r3_rt_guardian.py')
g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)


class MemoryAdmissionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        (self.root/'123').mkdir()
        self.ready=dict(memory_lock_required=True,memory_locked=True,
                        memory_virtual_kib=100,memory_resident_kib=30,memory_locked_kib=98)
        self.write()

    def tearDown(self):self.temp.cleanup()

    def write(self,virtual=120,resident=40,locked=118,swap=0):
        (self.root/'123/status').write_text(f'VmSize:\t{virtual} kB\nVmRSS:\t{resident} kB\nVmLck:\t{locked} kB\nVmSwap:\t{swap} kB\n')

    def validate(self,ready=None,read_only=False):
        return g.validate_memory_lock(123,self.ready if ready is None else ready,read_only,self.root)

    def test_full_coverage_after_growth_and_unmapping(self):
        self.assertTrue(self.validate()['locked'])
        self.write(virtual=80,resident=35,locked=78)
        self.assertTrue(self.validate()['locked'])

    def test_partial_or_complete_unlock_and_swap_refuse(self):
        for values in [dict(locked=117),dict(locked=0),dict(swap=1)]:
            with self.subTest(values=values):
                self.write(**values)
                with self.assertRaisesRegex(RuntimeError,'coverage lost'):self.validate()

    def test_native_boolean_alone_is_not_proof(self):
        for values in [dict(memory_locked=False),dict(memory_locked_kib=0),dict(memory_virtual_kib=20),dict(memory_resident_kib=True)]:
            with self.subTest(values=values),self.assertRaisesRegex(RuntimeError,'attestation refused'):
                self.validate(dict(self.ready,**values))

    def test_missing_proc_evidence_refuses(self):
        (self.root/'123/status').write_text('VmLck: 118 kB\n')
        with self.assertRaisesRegex(RuntimeError,'evidence missing'):self.validate()

    def test_unlocked_only_allowed_for_explicit_read_only(self):
        ready=dict(memory_lock_required=False,memory_locked=False)
        with self.assertRaisesRegex(RuntimeError,'mandatory'):self.validate(ready)
        self.assertFalse(self.validate(ready,True)['locked'])
        with self.assertRaisesRegex(RuntimeError,'fields absent'):self.validate({})


if __name__=='__main__':unittest.main()
