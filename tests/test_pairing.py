import pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from walker_mapping.pairing import PairQueue

class PairingTests(unittest.TestCase):
    def test_pairs_exact_stamps_and_preserves_intermediate_scans(self):
        q=PairQueue()
        for stamp in (10,20,30):q.cloud(stamp,'cloud'+str(stamp))
        q.pose(20,'pose20');q.pose(10,'pose10');q.pose(30,'pose30')
        self.assertEqual(q.pop(),('cloud10','pose10'))
        self.assertEqual(q.pop(),('cloud20','pose20'))
        self.assertEqual(q.pop(),('cloud30','pose30'))
        self.assertIsNone(q.pop())
    def test_pose_before_cloud_duplicates_and_late_arrivals(self):
        q=PairQueue()
        q.pose(20,'p20');q.cloud(20,'c20')
        self.assertEqual(q.pop(),('c20','p20'))
        q.cloud(20,'duplicate');q.pose(20,'duplicate');q.cloud(10,'late');q.pose(10,'late')
        self.assertIsNone(q.pop())
        q.pose(30,'p30');q.cloud(30,'c30')
        self.assertEqual(q.pop(),('c30','p30'))
    def test_overload_drops_oldest_and_bounds_unpaired_data(self):
        q=PairQueue(capacity=2,pending_capacity=3)
        for i in range(10):q.cloud(i,'c'+str(i))
        self.assertLessEqual(len(q.clouds),3)
        for i in range(10):q.pose(i,'p'+str(i))
        self.assertLessEqual(len(q.poses),3);self.assertLessEqual(len(q.ready),2)
        self.assertEqual(q.pop(),('c8','p8'));self.assertEqual(q.pop(),('c9','p9'))
        self.assertGreater(q.dropped,0)
if __name__=='__main__':unittest.main()
