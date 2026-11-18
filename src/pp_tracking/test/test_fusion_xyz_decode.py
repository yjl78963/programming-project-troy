"""Compare optimized decoding against the checkpoint reader on ROS wire layouts."""
from copy import deepcopy
import itertools
import math
import random
import struct
import unittest

from sensor_msgs.msg import PointCloud2, PointField
from pp_tracking.fusion_ros_adapter import xyz_layout, xyz_points


def reference(msg, maximum):
    fields, sizes = xyz_layout(msg, maximum)
    readers = [(struct.Struct(('>' if msg.is_bigendian else '<')+sizes[fields[n].datatype][0]),
                fields[n].offset) for n in ('x', 'y', 'z')]
    return tuple(tuple(reader.unpack_from(msg.data, row*msg.row_step+col*msg.point_step+offset)[0]
                       for reader, offset in readers)
                 for row in range(msg.height) for col in range(msg.width))


class DecodeTest(unittest.TestCase):
    def cloud(self, order=('x','y','z'), kinds=(7,7,7), big=False, width=3, height=2, padding=7):
        fields=[];offset=3
        for name,kind in zip(order,kinds):
            fields.append(PointField(name=name,offset=offset,datatype=kind,count=1))
            offset+=(4 if kind==7 else 8)+2
        msg=PointCloud2(height=height,width=width,point_step=offset+5,
            row_step=width*(offset+5)+padding,is_bigendian=big,fields=fields)
        raw=bytearray([0xa5])*(msg.row_step*height)
        rng=random.Random(42)
        for row in range(height):
            for col in range(width):
                for f in fields:
                    value=rng.uniform(-100.,100.)
                    struct.pack_into(('>' if big else '<')+('f' if f.datatype==7 else 'd'),
                        raw,row*msg.row_step+col*msg.point_step+f.offset,value)
        msg.data=bytes(raw)
        return msg

    def test_orders_mixed_precision_endianness_and_row_padding(self):
        for order,kinds,big in itertools.product(itertools.permutations(('x','y','z')),
                itertools.product((7,8),repeat=3),(False,True)):
            with self.subTest(order=order,kinds=kinds,big=big):
                msg=self.cloud(order,kinds,big)
                before=bytes(msg.data)
                self.assertEqual(xyz_points(msg,6),reference(msg,6))
                self.assertEqual(bytes(msg.data),before)
                self.assertTrue(all(type(v) is float for p in xyz_points(msg,6) for v in p))

    def test_contiguous_and_empty_organized_clouds(self):
        for width,height,padding in ((0,1,0),(0,3,9),(1,1,0),(100,1,0),(2,7,11)):
            msg=self.cloud(width=width,height=height,padding=padding)
            self.assertEqual(xyz_points(msg,100),reference(msg,100))

    def test_nonfinite_values_and_signed_zero_are_preserved(self):
        for kind,big in itertools.product((7,8),(False,True)):
            msg=self.cloud(kinds=(kind,)*3,big=big)
            raw=bytearray(msg.data)
            for f,value in zip(msg.fields,(float('nan'),float('inf'),-0.)):
                struct.pack_into(('>' if big else '<')+('f' if kind==7 else 'd'),raw,f.offset,value)
            msg.data=bytes(raw)
            actual=xyz_points(msg,6);expected=reference(msg,6)
            self.assertTrue(math.isnan(actual[0][0]))
            self.assertEqual(actual[0][1],expected[0][1])
            self.assertEqual(math.copysign(1.,actual[0][2]),-1.)
            self.assertEqual(actual[1:],expected[1:])

    def test_extra_fields_and_duplicate_points_are_preserved(self):
        msg=self.cloud(order=('z','x','y'))
        msg.fields=list(reversed(msg.fields))+[PointField(name='intensity',offset=0,datatype=2,count=1)]
        raw=bytearray(msg.data);raw[msg.point_step:2*msg.point_step]=raw[:msg.point_step]
        msg.data=bytes(raw)
        actual=xyz_points(msg,6)
        self.assertEqual(actual,reference(msg,6));self.assertEqual(actual[0],actual[1])

    def test_invalid_layouts_still_reject_before_decoding(self):
        mutations=(lambda m:setattr(m,'height',0),lambda m:setattr(m,'row_step',1),
            lambda m:setattr(m,'data',bytes(m.data)[:-1]),lambda m:setattr(m.fields[0],'count',2),
            lambda m:setattr(m.fields[0],'datatype',6),lambda m:setattr(m.fields[0],'offset',m.point_step),
            lambda m:setattr(m.fields[1],'offset',m.fields[0].offset),
            lambda m:setattr(m,'fields',list(m.fields)+[deepcopy(m.fields[0])]))
        for mutate in mutations:
            msg=self.cloud();mutate(msg)
            with self.assertRaises(ValueError) as old:reference(msg,6)
            with self.assertRaises(ValueError) as new:xyz_points(msg,6)
            self.assertEqual(str(old.exception),str(new.exception))
        with self.assertRaisesRegex(ValueError,'INVALID_POINTCLOUD_LAYOUT'):xyz_points(self.cloud(),5)


if __name__=='__main__':unittest.main()
