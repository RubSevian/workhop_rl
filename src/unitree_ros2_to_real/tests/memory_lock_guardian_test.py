## @file memory_lock_guardian_test.py
# @brief Independent /proc evidence, including lost/partial memory-lock coverage.
"""Independent /proc evidence, including lost/partial memory-lock coverage."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('guardian_memory',Path(__file__).resolve().parents[1]/'scripts/r3_rt_guardian.py')
g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)


## @brief Check memory lock guardian contracts, including full coverage after growth and unmapping, partial
#   or complete unlock and swap refuse, native boolean alone is not proof.
class MemoryAdmissionTests(unittest.TestCase):
    ## @brief Construct a fresh isolated fixture for each regression case.
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        (self.root/'123').mkdir()
        self.ready=dict(memory_lock_required=True,memory_locked=True,
                        memory_virtual_kib=100,memory_resident_kib=30,memory_locked_kib=98)
        self.write()

    ## @brief Release resources created by the current isolated regression fixture.
    def tearDown(self):self.temp.cleanup()

    ## @brief Supply the synthetic write behavior used by this regression fixture; delegates to `(self.root
    #   / '123/status').write_text`.
    # @param virtual Virtual supplied to `(self.root / '123/status').write_text` by this helper.
    # @param resident Resident supplied to `(self.root / '123/status').write_text` by this helper.
    # @param locked Locked supplied to `(self.root / '123/status').write_text` by this helper.
    # @param swap Swap supplied to `(self.root / '123/status').write_text` by this helper.
    def write(self,virtual=120,resident=40,locked=118,swap=0):
        (self.root/'123/status').write_text(f'VmSize:\t{virtual} kB\nVmRSS:\t{resident} kB\nVmLck:\t{locked} kB\nVmSwap:\t{swap} kB\n')

    ## @brief Validate the supplied evidence against this component stated invariants.
    # @param ready Native runtime readiness record used for the stated admission check.
    # @param read_only Whether this execution is observational and must not require physical RT authority.
    # @return The result produced by `g.validate_memory_lock` after the preceding validation/projection
    #   steps.
    def validate(self,ready=None,read_only=False):
        return g.validate_memory_lock(123,self.ready if ready is None else ready,read_only,self.root)

    ## @brief Verify that full coverage after growth and unmapping.
    def test_full_coverage_after_growth_and_unmapping(self):
        self.assertTrue(self.validate()['locked'])
        self.write(virtual=80,resident=35,locked=78)
        self.assertTrue(self.validate()['locked'])

    ## @brief Verify that partial or complete unlock and swap refuse.
    def test_partial_or_complete_unlock_and_swap_refuse(self):
        for values in [dict(locked=117),dict(locked=0),dict(swap=1)]:
            with self.subTest(values=values):
                self.write(**values)
                with self.assertRaisesRegex(RuntimeError,'coverage lost'):self.validate()

    ## @brief Verify that native boolean alone is not proof.
    def test_native_boolean_alone_is_not_proof(self):
        for values in [dict(memory_locked=False),dict(memory_locked_kib=0),dict(memory_virtual_kib=20),dict(memory_resident_kib=True)]:
            with self.subTest(values=values),self.assertRaisesRegex(RuntimeError,'attestation refused'):
                self.validate(dict(self.ready,**values))

    ## @brief Verify that missing proc evidence refuses.
    def test_missing_proc_evidence_refuses(self):
        (self.root/'123/status').write_text('VmLck: 118 kB\n')
        with self.assertRaisesRegex(RuntimeError,'evidence missing'):self.validate()

    ## @brief Verify that unlocked only allowed for explicit read only.
    def test_unlocked_only_allowed_for_explicit_read_only(self):
        ready=dict(memory_lock_required=False,memory_locked=False)
        with self.assertRaisesRegex(RuntimeError,'mandatory'):self.validate(ready)
        self.assertFalse(self.validate(ready,True)['locked'])
        with self.assertRaisesRegex(RuntimeError,'fields absent'):self.validate({})


if __name__=='__main__':unittest.main()
