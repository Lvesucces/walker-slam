import pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'scripts'))
class CalibrationTests(unittest.TestCase):
    def test_measured_fallback_but_live_mismatch_is_not_hidden(self):
        import preflight
        self.assertTrue(hasattr(preflight,'select_extrinsic'),'measured fallback missing')
        measured={'translation':[-.011,-.02329,.04412],'quaternion':[0.,0.,0.,1.]}
        self.assertEqual(preflight.select_extrinsic(None,measured,measured),measured)
        wrong={**measured,'translation':[0.,0.,0.]}
        with self.assertRaises(ValueError):preflight.select_extrinsic(wrong,measured,measured)
        with self.assertRaises(ValueError):preflight.select_extrinsic(None,None,measured)
        with self.assertRaises(ValueError):preflight.select_extrinsic(None,wrong,measured)
