import math
import unittest
from types import SimpleNamespace as NS
from seer_control.sim_lm6 import LM6Arrival
from seer_control.spatial_ui import _tool_collision_components

class LM6Tests(unittest.TestCase):
 def step(self,g,t=0.,**kw):
  args=dict(context='SIM',eligible=True,busy=False,navigating=False,pose=dict(x=12.,y=8.,speed=0.),node=dict(x=12.,y=8.),now=t)
  args.update(kw);return g.update(**args)
 def test_settled_arrival_once_without_route_history(self):
  g=LM6Arrival();self.assertFalse(self.step(g));self.assertTrue(self.step(g,.5));self.assertFalse(self.step(g,1.))
 def test_return_rearms_after_navigation(self):
  g=LM6Arrival();self.step(g);self.step(g,.5);self.step(g,1,navigating=True)
  self.assertFalse(self.step(g,2));self.assertTrue(self.step(g,2.5))
 def test_demo_base_motion_does_not_rearm_while_busy(self):
  g=LM6Arrival();self.step(g);self.step(g,.5)
  self.step(g,1,busy=True,pose=dict(x=11.,y=8.,speed=0.))
  self.assertFalse(self.step(g,2))
 def test_real_disconnected_busy_and_moving_do_not_start(self):
  for change in [dict(eligible=False),dict(busy=True),dict(navigating=True),dict(pose=dict(x=12,y=8,speed=.1)),dict(pose=dict(x=12,y=8,speed=0,stopped=True)),dict(node=None)]:
   g=LM6Arrival();self.assertFalse(self.step(g,0,**change));self.assertFalse(self.step(g,2,**change))
 def test_invalid_coordinates_do_not_start(self):
  g=LM6Arrival();self.assertFalse(self.step(g,pose=dict(x=float('nan'),y=8,speed=0)))
 def test_named_parts_do_not_follow_color_mesh_order(self):
  asset=NS(collision_component_bounds={'hook':((1,2,3),(2,4,6))},links={'base_link':[]})
  parts=_tool_collision_components(asset)
  self.assertEqual(parts[0][0],'hook');self.assertEqual(parts[0][2],(1.5,3.,4.5));self.assertEqual(parts[0][3],(1,2,3))

class FixturePlacementTests(unittest.TestCase):
 def fixture(self,real=False):
  from seer_control.spatial_ui import SpatialMixin
  class Var:
   def set(self,value):self.value=value
  door=NS(faces=[((-.04,-.84,.36),(-.01,-.84,.46),(-.01,-.83,.36))],face_materials=[36])
  view=NS(cad_asset=NS(door_parts=[dict(name='door:1',asset=door)]),mount=[.35,0,.5085,0,0,2.356],cad_origin=[99,99,.78,0,0,0],cad_doors_auto=Var())
  app=NS(real=real,world3d=view,map=NS(nodes={'LM6':dict(x=12,y=8)}),log=lambda *a:None)
  return SpatialMixin,app
 def test_old_profile_does_not_skip_sim_placement(self):
  mixin,app=self.fixture();mixin._spatial_place_cell_at_lm6(app,{'assembly_version':'lm6-wall-parallel-dd-mirrored-hook-20261102'})
  self.assertAlmostEqual(app.world3d.cad_origin[1],9.4)
  self.assertEqual(app._lm6_original_origin,[99,99,.78,0,0,0])
 def test_real_geometry_is_never_repositioned(self):
  mixin,app=self.fixture(True);mixin._spatial_place_cell_at_lm6(app,{})
  self.assertEqual(app.world3d.cad_origin,[99,99,.78,0,0,0])

class ManualStartTests(unittest.TestCase):
 def test_lm6_stationary_tick_never_starts_motion(self):
  from unittest.mock import Mock
  from seer_control.spatial_ui import SpatialMixin
  app=NS(real=False,world3d=NS(cad_origin=[12,9.4,.78,0,0,0]),_spatial_run_hook_demo=Mock())
  for _ in range(3):SpatialMixin._spatial_lm6_fixture_tick(app)
  app._spatial_run_hook_demo.assert_not_called()
 def test_real_mode_restores_saved_origin_without_motion(self):
  from unittest.mock import Mock
  from seer_control.spatial_ui import SpatialMixin
  app=NS(real=True,world3d=NS(cad_origin=[12,9.4,.78,0,0,0]),_lm6_original_origin=[1,2,.78,0,0,0],_spatial_run_hook_demo=Mock())
  SpatialMixin._spatial_lm6_fixture_tick(app)
  self.assertEqual(app.world3d.cad_origin,[1,2,.78,0,0,0])
  app._spatial_run_hook_demo.assert_not_called()
