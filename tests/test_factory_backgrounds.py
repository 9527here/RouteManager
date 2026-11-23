"""NVIDIA网格厂房的来源、种子与模块空间变换回归。"""
import unittest
from unittest.mock import patch
from pathlib import Path
import json,tempfile
import numpy as np
from scripts.factory_backgrounds import select_scene,compact_boxes,prepared_for_view,CODE_SHA256
from scripts.nvidia_factory_assets import module_matrix,layout,select_assemblies,surface_height
from scripts.view_randomization import sample_key_light


class FactoryTests(unittest.TestCase):
    def test_seed_pool_and_explicit_choice(self):
        self.assertEqual(select_scene(7),select_scene(7))
        self.assertEqual(select_scene(999,'nv_workshop')['id'],'nv_workshop')
        self.assertEqual({select_scene(i)['id'] for i in range(100)}, {'nv_workshop','nv_warehouse','nv_sorting','nv_packing','nv_logistics','nv_service'})
        with self.assertRaises(ValueError):select_scene(2,'quanzhou')

    def test_actual_bbox_bottom_anchor_and_yaw_use_usd_row_vectors(self):
        matrix,lo,hi=module_matrix({'position':[5,6,0],'yaw_deg':90},[[0,-3,0],[.2,3,3.1]])
        np.testing.assert_allclose(lo,[2,5.9,0],atol=1e-12)
        np.testing.assert_allclose(hi,[8,6.1,3.1],atol=1e-12)
        np.testing.assert_allclose(np.array([.1,0,0,1])@matrix,[5,6,0,1],atol=1e-12)

    def test_workshop_has_no_floor_clutter_and_warehouse_boxes_are_on_shelves(self):
        self.assertFalse(any('CardBox' in row['part'] for row in layout('nv_workshop')))
        boxes=[r for r in layout('nv_warehouse') if 'CardBox' in r['part']]
        self.assertTrue(boxes)
        rows={r['id']:r for r in layout('nv_warehouse') if 'id' in r}
        self.assertTrue(all(row.get('support') in rows for row in boxes))
        self.assertTrue(all(rows[row['support']]['assembly']==row['assembly'] for row in boxes))

    def test_occluded_shelf_drops_its_boxes_and_frames_together(self):
        members=[{'index':i,'row':{'assembly':'rack'},'visible':True,'overlap':False,'blocks':i==1} for i in range(3)]
        self.assertEqual(select_assemblies(members),set())
        members[1]['blocks']=False;members[0]['visible']=False
        self.assertEqual(select_assemblies(members),{0,1,2})

    def test_box_rests_on_surface_below_its_footprint_not_tall_edge_beam(self):
        triangles=np.array([[[-2,-1,.3],[2,-1,.3],[2,1,.3]],[[-2,-1,.3],[2,1,.3],[-2,1,.3]],
                            [[1.9,-1,.5],[2,-1,.5],[2,1,.5]]])
        self.assertAlmostEqual(surface_height(triangles,[[-.4,-.3],[.4,.3],[0,0]]),.3)
        with self.assertRaises(ValueError):surface_height(triangles,[[3.,0]])

    def test_direction_repeats_changes_and_points_down(self):
        self.assertEqual(sample_key_light(4),sample_key_light(4))
        a,b=sample_key_light(4)['direction_world'],sample_key_light(5)['direction_world']
        self.assertFalse(np.allclose(a,b));self.assertLess(a[2],0)
        self.assertAlmostEqual(np.linalg.norm(a),1.)

    def test_compaction_keeps_uncovered_regions(self):
        outer={'path':'outer','min':[0,0,0],'max':[2,2,2]}
        inner={'path':'inner','min':[.5,.5,.5],'max':[1,1,1]}
        other={'path':'other','min':[-1,0,0],'max':[0,1,1]}
        self.assertEqual(compact_boxes([inner,outer,outer,other]),[outer,other])

    def test_prepared_background_rejects_changed_native_snapshot_before_mount(self):
        camera={'path':'/Camera','projection':'perspective','world_matrix':np.eye(4).tolist(),
                'projection_matrix':np.eye(4).tolist(),'clipping':[.1,100.]}
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'plan.json'
            path.write_text(json.dumps({'camera':camera,'runtime':{'native':'old'},'implementation_sha256':CODE_SHA256}))
            with patch('scripts.factory_backgrounds.request_for_view',return_value={'camera':camera,'runtime':{'native':'changed'}}):
                with self.assertRaisesRegex(RuntimeError,'变化'):
                    prepared_for_view(object(),{'factory_prepared':str(path),'seed':1},camera)

    def test_busy_http_retries_only_unaccepted_409(self):
        import urllib.error
        from unittest.mock import MagicMock
        from scripts.factory_backgrounds import _remote
        busy=urllib.error.HTTPError('http://localhost',409,'busy',{},None)
        response=MagicMock();response.__enter__.return_value.read.return_value=b'ok'
        with patch('urllib.request.urlopen',side_effect=[busy,response]) as call,patch('time.sleep'):
            self.assertEqual(_remote('pass'),b'ok')
        self.assertEqual(call.call_count,2)
        failed=urllib.error.HTTPError('http://localhost',500,'failed',{},None)
        with patch('urllib.request.urlopen',side_effect=failed) as call:
            with self.assertRaises(urllib.error.HTTPError):_remote('pass')
        self.assertEqual(call.call_count,1)

    def test_same_scene_seed_changes_composition_and_layout_reproducibly(self):
        names=['SM_WallA_6M.usd','SM_WallB_6M.usd','SM_PaletteA_01.usd','SM_PaletteA_02.usd','SM_PushcartA_02.usd','dolly.usd','SM_CratePlastic_A_01.usd']
        parts={name:{'bounds':[[0,0,0],[1,1,1]]} for name in names}
        a=layout('nv_logistics',11,parts)
        self.assertEqual(a,layout('nv_logistics',11,parts))
        self.assertNotEqual(a,layout('nv_logistics',12,parts))

    def test_equipment_assemblies_cannot_interpenetrate(self):
        a={'index':0,'row':{'assembly':'a','role':'equipment'},'visible':True,'overlap':False,'blocks':False,'lo':np.array([0,0,0]),'hi':np.array([1,1,1])}
        b={**a,'index':1,'row':{'assembly':'b','role':'equipment'}}
        self.assertEqual(select_assemblies([a,b]),{0})

    def test_factory_ceiling_rig_stays_above_scene_and_varies_moderately(self):
        from scripts.view_randomization import sample_ceiling_lights
        a=sample_ceiling_lights(9)
        self.assertEqual(a,sample_ceiling_lights(9));self.assertNotEqual(a,sample_ceiling_lights(10))
        self.assertEqual(len(a),9)
        for light in a:
            self.assertEqual(light['direction_world'],[0.,0.,-1.])
            self.assertGreater(light['position_m'][2],5.)
            self.assertGreater(light['intensity'],2000.)
            self.assertTrue(5000.<=light['temperature']<=6200.)

    def test_floor_defaults_on_and_explicit_later_opt_out_is_preserved(self):
        from types import SimpleNamespace
        from scripts.collection_randomization import settings,normalize
        self.assertTrue(settings(SimpleNamespace(_genie_ui_settings={'surface_materials':False}))['surface_materials'])
        self.assertFalse(settings(SimpleNamespace(_genie_ui_settings={'factory_variety_version':2,'surface_materials':False}))['surface_materials'])
        self.assertTrue(normalize({'enabled':True,'lights':False,'surface_materials':True})['surface_materials'])

    def test_floor_material_styles_vary_and_stay_rough(self):
        from scripts.view_randomization import sample_floor_material
        a=sample_floor_material(8,'/World/ground_plane/geom','epoxy')
        self.assertEqual(a,sample_floor_material(8,'/World/ground_plane/geom','epoxy'))
        self.assertEqual(a['floor_style'],'epoxy');self.assertGreaterEqual(a['roughness'],.68)
        styles={sample_floor_material(i,'/World/ground_plane/geom')['floor_style'] for i in range(100)}
        self.assertEqual(styles,{'concrete','epoxy','tiles','marked'})

    def test_visible_placement_retries_follow_camera_without_entering_robot_zone(self):
        from scripts.nvidia_factory_assets import plan_visible_assemblies
        n,f=.1,100.
        camera={'world_matrix':[[0,0,-1,0],[0,1,0,0],[1,0,0,0],[1,0,1.2,1]],
                'projection_matrix':[[1.7,0,0,0],[0,2.3,0,0],[0,0,-(f+n)/(f-n),-1],[0,0,-2*f*n/(f-n),0]]}
        protected=[{'path':'robot_background_exclusion','min':[-1.4,-1.4,-1],'max':[1.4,1.4,2.5]}]
        parts={'equipment.usd':{'bounds':[[-.5,-.5,0],[.5,.5,1]]}}
        rows=[{'part':'equipment.usd','position':[3,4,0],'yaw_deg':0.,'role':'equipment','assembly':'equipment'}]
        result=plan_visible_assemblies(rows,parts,camera,protected,42)
        self.assertEqual(select_assemblies(result),{0})
        self.assertTrue(result[0]['visible'])
        self.assertLessEqual(result[0]['hi'][0],-1.52)


if __name__=='__main__':unittest.main()
