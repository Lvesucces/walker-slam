import pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'scripts'))
class FreshnessTests(unittest.TestCase):
    def test_recent_burst_and_republished_old_grid_do_not_pass(self):
        import verify_live
        self.assertTrue(hasattr(verify_live,'fresh_stream'),'fresh stream gate missing')
        self.assertFalse(verify_live.fresh_stream([12.,12.1,12.2],1000000000,15.,15000000000,15.,5.))
        self.assertFalse(verify_live.fresh_stream([13.,14.,15.],1000000000,15.,15000000000,15.,.1))
        self.assertTrue(verify_live.fresh_stream([x/10 for x in range(1,151)],14900000000,15.,15000000000,15.,5.))
