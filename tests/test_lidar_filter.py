import array,copy,importlib,importlib.util,pathlib,struct,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from sensor_msgs.msg import PointCloud2,PointField

STAMP=1793950000000000000
def cloud(points,rows=1,padding=0):
    records=[struct.pack('<ffffBBd',*p,17+i,3,float(STAMP+i*1000000)) for i,p in enumerate(points)]
    m=PointCloud2();m.header.frame_id='lidar';m.header.stamp.sec=STAMP//10**9;m.header.stamp.nanosec=STAMP%10**9
    m.height=rows;m.width=len(records)//rows;m.point_step=26;m.row_step=m.width*26+padding
    m.fields=[PointField(name=n,offset=o,datatype=t,count=1) for n,o,t in
        [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('tag',16,2),('line',17,2),('timestamp',18,8)]]
    m.data=array.array('B',b''.join(b''.join(records[r*m.width:(r+1)*m.width])+b'P'*padding for r in range(rows)))
    m.is_dense=False
    return m,records

class LidarFilterTests(unittest.TestCase):
    def setUp(self):
        spec=importlib.util.find_spec('walker_mapping.lidar_filter')
        self.assertIsNotNone(spec,'front-half software filter is missing')
        self.filter=importlib.import_module('walker_mapping.lidar_filter').filter_cloud
    def test_forward_boundary_and_near_invalid_rejection_preserve_full_record_bytes(self):
        m,records=cloud([(2.,0.,0.,1.),(-2.,0.,0.,2.),(0.,1.,0.,3.),(-0.,-1.,0.,4.),(.1,0.,0.,5.),(float('nan'),0.,0.,6.),(1.,0.,0.,float('nan'))])
        before=copy.deepcopy(m);out,stats=self.filter(m)
        self.assertEqual(bytes(out.data),records[0]+records[2]+records[3])
        self.assertEqual(out.header,m.header);self.assertEqual(out.fields,m.fields);self.assertEqual(m,before)
        self.assertEqual((out.width,out.height,out.point_step,out.row_step),(3,1,26,78))
        self.assertEqual(stats['input_points'],7);self.assertEqual(stats['kept_points'],3)
        self.assertEqual(stats['rear_points'],1);self.assertEqual(stats['near_points'],1);self.assertEqual(stats['invalid_points'],2)
    def test_row_padding_does_not_become_points(self):
        m,records=cloud([(1.,0.,0.,1.),(-1.,0.,0.,2.),(-2.,0.,0.,3.),(2.,0.,0.,4.)],rows=2,padding=7)
        out,_=self.filter(m);self.assertEqual(bytes(out.data),records[0]+records[3]);self.assertEqual(out.row_step,52)
    def test_configured_range_boundary_and_empty_subset(self):
        m,records=cloud([(.5,0.,0.,1.),(.25,0.,0.,2.)])
        out,_=self.filter(m,min_range=.5);self.assertEqual(bytes(out.data),records[0])
        m,_=cloud([(-1.,0.,0.,1.)]);out,stats=self.filter(m)
        self.assertEqual((out.width,out.height,out.row_step,len(out.data)),(0,1,0,0));self.assertEqual(out.header,m.header)
        empty,_=cloud([]);out,_=self.filter(empty);self.assertEqual(len(out.data),0)
    def test_off_mode_forwards_original_organized_message_without_mutating_it(self):
        m,_=cloud([(-1.,0.,0.,1.),(.1,0.,0.,2.),(float('nan'),0.,0.,3.),(1.,0.,0.,4.)],rows=2,padding=3)
        out,stats=self.filter(m,mode='off');self.assertEqual(out,m);self.assertEqual(stats['kept_points'],4)
    def test_bad_schema_stride_frame_and_configuration_are_rejected(self):
        m,_=cloud([(1.,0.,0.,1.)])
        for change in [lambda x:setattr(x,'point_step',25),lambda x:setattr(x,'row_step',25),
                       lambda x:setattr(x,'is_bigendian',True),lambda x:setattr(x.header,'frame_id','unknown'),
                       lambda x:setattr(x.fields[0],'count',2),lambda x:x.fields.append(copy.deepcopy(x.fields[0])),
                       lambda x:setattr(x,'data',array.array('B',b'x'))]:
            bad=copy.deepcopy(m);change(bad)
            with self.assertRaises(ValueError):self.filter(bad)
        for kw in [dict(mode='typo'),dict(min_range=-1.),dict(min_range=float('nan'))]:
            with self.assertRaises(ValueError):self.filter(m,**kw)
    def test_invalid_time_in_removed_rear_point_cannot_bypass_parser_guard(self):
        m,_=cloud([(-1.,0.,0.,1.)])
        for stamp in [float('nan'),float(STAMP+300000000),float(STAMP-10000000)]:
            bad=copy.deepcopy(m);data=bytearray(bad.data);struct.pack_into('<d',data,18,stamp);bad.data=array.array('B',data)
            with self.assertRaises(ValueError):self.filter(bad)

if __name__=='__main__':unittest.main()
