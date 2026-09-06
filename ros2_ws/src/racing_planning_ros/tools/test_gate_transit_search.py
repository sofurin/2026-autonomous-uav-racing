import copy
import sys
import unittest
import numpy as np
from gate_transit_candidate_search import (transit_templates, gate_derivatives, transit_acceleration,
    correct_transit, height_refinement_targets, transit_options, refined_transit_options)
from retime_candidates import solve_requests

BINARY=sys.argv.pop(1)


class GateTransitTest(unittest.TestCase):
    def test_refinement_backend_preserves_total_original_waypoint_bound(self):
        base=dict(start=[0,.1,0],velocity=[.3,0,0],waypoints=[[1,0,0],[1.5,0,0]],durations=[1,1])
        context=dict(gate_rotation=np.array([[0,0,-1],[1,0,0],[0,-1,0]],dtype=float))
        options,_,_=transit_options(BINARY,base,context)
        previous=dict(trials=[dict(envelope=dict(witness_margin_m=-.01)) for _ in options])
        refined,_,_=refined_transit_options(BINARY,base,context,previous)
        self.assertTrue(refined);self.assertLessEqual(len(refined),24)
        results=solve_requests(BINARY,[o['request'] for o in refined])
        for option,result in zip(refined,results):
            np.testing.assert_allclose(gate_derivatives(result,option['request']['durations']),option['desired_gate_derivatives'],atol=1e-7)
            shifts=np.asarray(option['pre_post_waypoint_shifts_m'])
            self.assertLessEqual(float(np.max(np.linalg.norm(shifts,axis=1))),.25)
            original=np.asarray(option['request']['waypoints'])[[0,2]]-shifts
            np.testing.assert_allclose(original[1],[1.25,0,0],atol=1e-8)
            np.testing.assert_allclose(original[0][1:],[0,0],atol=1e-8)

    def test_height_refinement_keeps_normal_speed_and_thrust_axis(self):
        up=np.array([np.sin(.15),0,np.cos(.15)]);normal=np.array([np.cos(.15),0,-np.sin(.15)])
        desired=np.array([-.9*normal,transit_acceleration(up)])
        targets=height_refinement_targets(desired,up)
        self.assertEqual(len(targets),8)
        for target in targets:
            self.assertAlmostEqual(float(target[0]@normal),-.9,places=12)
            thrust=target[1]+[0,0,9.81]
            np.testing.assert_allclose(thrust/np.linalg.norm(thrust),up,atol=1e-12)
            self.assertLessEqual(abs(float((target[0]-desired[0])@up)),.030000001)
            self.assertLessEqual(abs(float((target[1]-desired[1])@up)),.100000001)

    def test_thrust_alignment_preserves_local_height_acceleration(self):
        up=np.array([np.sin(.15),0,np.cos(.15)])
        a=transit_acceleration(up)
        self.assertAlmostEqual(float(a@up),0,places=12)
        thrust=a+[0,0,9.81]
        np.testing.assert_allclose(thrust/np.linalg.norm(thrust),up)
        np.testing.assert_allclose(transit_acceleration(-up),a)
        self.assertIsNone(transit_acceleration([1,0,0]))
        with self.assertRaises(ValueError):transit_acceleration([0,0,2])

    def test_templates_preserve_boundary_and_order(self):
        base=dict(start=[0,.1,0],velocity=[.3,0,0],waypoints=[[1,0,0],[1.5,0,0]],durations=[1,1])
        templates=transit_templates(base,np.array([-1,0,0]))
        self.assertTrue(templates);self.assertLessEqual(len(templates),36)
        for r in templates:
            self.assertEqual(r['start'],base['start']);self.assertEqual(r['velocity'],base['velocity'])
            self.assertEqual(r['waypoints'][1],base['waypoints'][0]);self.assertEqual(r['waypoints'][3],base['waypoints'][1])
            self.assertEqual(r['waypoints'][2],[1.25,0,0]);self.assertEqual(len(r['durations']),4)
            self.assertGreaterEqual(min(r['durations']),.25)

    def test_backend_two_point_response_matches_all_axes_and_states(self):
        r=dict(start=[0,.1,0],velocity=[.3,-.1,0],waypoints=[[.5,0,0],[1,0,0],[1.25,0,0],[1.5,0,0]],durations=[1,1,.5,.5])
        probes=[r]
        for waypoint in (0,2):
            for axis in range(3):
                p=copy.deepcopy(r);p['waypoints'][waypoint][axis]+=.01;probes.append(p)
        results=solve_requests(BINARY,probes)
        d=[gate_derivatives(s,r['durations']) for s in results]
        response=np.column_stack([(d[i][...,0]-d[0][...,0])/.01 for i in (1,4)])
        for col,start in enumerate((1,4)):
            for axis in range(3):
                change=(d[start+axis]-d[0])/.01
                expected=np.zeros((2,3));expected[:,axis]=response[:,col]
                np.testing.assert_allclose(change,expected,atol=1e-8)
        shifts=np.array([[.02,-.01,.03],[-.02,.03,-.01]])
        desired=d[0]+response@shifts
        request,actual=correct_transit(r,[-1,0,0],d[0],response,desired)
        np.testing.assert_allclose(actual,shifts,atol=1e-9)
        self.assertEqual(request['waypoints'][1],r['waypoints'][1]);self.assertEqual(request['waypoints'][3],r['waypoints'][3])
        result=solve_requests(BINARY,[request])[0]
        np.testing.assert_allclose(gate_derivatives(result,r['durations']),desired,atol=1e-7)

    def test_singular_excess_shift_or_crossed_gate_side_rejected(self):
        r=dict(start=[0,0,0],velocity=[.3,0,0],waypoints=[[.5,0,0],[1,0,0],[1.25,0,0],[1.5,0,0]],durations=[1,1,.5,.5])
        self.assertIsNone(correct_transit(r,[-1,0,0],np.zeros((2,3)),np.zeros((2,2)),np.zeros((2,3))))
        for shift in ([[0,.3,0],[0,0,0]],[[0,0,0],[-.2,0,0]],[[0,0,0],[.2,0,0]]):
            self.assertIsNone(correct_transit(r,[-1,0,0],np.zeros((2,3)),np.eye(2),shift))


if __name__=='__main__':unittest.main()
