"""Optional real OpenGL single-window compositor/control smoke test."""
import os
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
import mujoco

@unittest.skipUnless(os.environ.get('INNOSTAR_GUI_TESTS')=='1','requires explicit desktop OpenGL test')
class UnifiedViewerTests(unittest.TestCase):
    def test_real_restart_preserves_recording_and_initializes_selected_door(self):
        import io,json
        from contextlib import redirect_stdout
        from sim.unified_viewer import UnifiedViewer
        from sim.run_inspection import main
        from sim.mission_options import RestartRequest
        instances=[]
        def factory(*args,**kwargs):
            view=UnifiedViewer(*args,visible=False,**kwargs);instances.append(view)
            original=view.controls;calls=[0]
            def controls():
                calls[0]+=1
                if calls[0]==4:
                    view.first_room='W322';view.start_door='D-W322';view.scope='room';view.request_restart()
                return original()
            if len(instances)==1:view.controls=controls
            return view
        with tempfile.TemporaryDirectory() as folder:
            argv=['--viewer','--no-sensors','--record-ui','--max-time','.20','--output',folder]
            with patch('sim.unified_viewer.UnifiedViewer',side_effect=factory),redirect_stdout(io.StringIO()):
                request=main(argv)
                self.assertIsInstance(request,RestartRequest)
                result=main(argv,mission_override=request.options)
            runs=sorted(Path(folder).glob('run_*'))
            self.assertEqual(len(runs),2);self.assertEqual(result,2)
            first=json.loads((runs[0]/'inspection_results.json').read_text())
            second=json.loads((runs[1]/'inspection_results.json').read_text())
            self.assertEqual(first['status'],'restarted');self.assertEqual(second['targets_requested'],60)
            self.assertEqual(second['mission_options']['first_room'],'W322')
            self.assertEqual(second['mission_options']['start_door'],'D-W322')
            scene=json.loads((Path(__file__).resolve().parents[1]/'assets/scene.json').read_text())
            door=next(d for d in scene['doors'] if d['id']=='D-W322')
            np.testing.assert_allclose(second['spawn'],[door['center'][0]-.9,door['center'][1],0])
            for run in runs:
                videos=list((run/'recordings').glob('*.mp4'));self.assertEqual(len(videos),1)
                metadata=json.loads(videos[0].with_suffix('.json').read_text())
                self.assertTrue(metadata['complete_file']);self.assertEqual(metadata['samples'][0]['simulation_time_s'],0.)
                state=json.loads((run/'inspection_results.json').read_text())
                self.assertFalse(state['unexpected_contact_pairs'])

    def test_three_panels_render_in_one_framebuffer_and_controls_switch(self):
        import glfw
        from OpenGL import GL
        from sim.unified_viewer import UnifiedViewer
        model=mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1]/'assets/animalroom.xml'))
        data=mujoco.MjData(model);mujoco.mj_resetDataKeyframe(model,data,0);mujoco.mj_forward(model,data)
        view=UnifiedViewer(model,data,visible=False)
        try:
            colors=[(220,30,40),(30,220,40),(30,40,220)]
            images=[np.full((90,160,3),color,np.uint8) for color in colors]
            view.set_panels(dict(rgb=images[0],rgb_annotated=images[0],depth_color=images[1],thermal_color=images[2]),{})
            with patch.object(glfw,'swap_buffers'):
                view.sync(force=True)
                width,height=glfw.get_framebuffer_size(view.window)
                GL.glReadBuffer(GL.GL_BACK)
                for rect,color in zip(view.panel_rects,colors):
                    x=rect.left+rect.width//2;y=rect.bottom+rect.height//2
                    pixel=np.frombuffer(GL.glReadPixels(x,y,1,1,GL.GL_RGB,GL.GL_UNSIGNED_BYTE),dtype=np.uint8)
                    np.testing.assert_allclose(pixel,color,atol=1)
                self.assertEqual(GL.glGetError(),GL.GL_NO_ERROR)
            self.assertEqual(len(view.sliders),3)
            view._key(view.window,glfw.KEY_M,0,glfw.PRESS,0);self.assertEqual(view.controls()['mode'],'manual')
            view.drag=view.sliders[0];view._slider_set(view.drag[1]+view.drag[3]);self.assertAlmostEqual(view.targets['torso_lift'],1.25)
            view._key(view.window,glfw.KEY_N,0,glfw.PRESS,0);self.assertTrue(view.controls()['night'])
            view._key(view.window,glfw.KEY_P,0,glfw.PRESS,0);self.assertTrue(view.controls()['paused'])
            view._key(view.window,glfw.KEY_G,0,glfw.PRESS,0);self.assertEqual(view.view_mode,'overview')
            view._key(view.window,glfw.KEY_G,0,glfw.PRESS,0);self.assertEqual(view.view_mode,'front')
            with patch.object(glfw,'swap_buffers'):
                view.sync(force=True)
                self.assertTrue(all(g.objid in view.front_geom_ids for g in view.scene.geoms[:view.scene.ngeom]))
                self.assertEqual(GL.glGetError(),GL.GL_NO_ERROR)
                glfw.set_window_size(view.window,960,720);glfw.poll_events();view.sync(force=True)
                self.assertGreater(min(s[2] for s in view.sliders),0)
            view._key(view.window,glfw.KEY_R,0,glfw.PRESS,0)
            self.assertIsNotNone(view.controls()['restart']);self.assertIsNone(view.controls()['restart'])
            self.assertGreater(min(r.bottom for _,r,_ in view.buttons),0)
            # Encode the actual composed GL framebuffer, not just synthetic
            # arrays. Check image orientation and the RGB panel after decode.
            from sim.window_recording import WindowRecording
            import imageio.v2 as imageio
            with tempfile.TemporaryDirectory() as folder:
                view.recording=WindowRecording(folder)
                view.toggle_recording();view.sync(force=True);view.toggle_recording()
                self.assertTrue(view.recording.path.exists())
                reader=imageio.get_reader(str(view.recording.path));frame=reader.get_data(0);reader.close()
                rect=view.panel_rects[0];x=rect.left+rect.width//2;y=frame.shape[0]-rect.bottom-rect.height//2-1
                np.testing.assert_allclose(frame[y,x],colors[0],atol=10)
        finally:view.close()

if __name__=='__main__':unittest.main()
