"""Optional desktop widget regression: INNOSTAR_GUI_TESTS=1 make test."""
import os
import unittest
from sim.camera_views import CameraViews

@unittest.skipUnless(os.environ.get('INNOSTAR_GUI_TESTS')=='1','requires explicit desktop GUI test')
class CameraWidgetTests(unittest.TestCase):
    def test_disabled_sliders_display_actual_and_manual_keeps_pose(self):
        import tkinter as tk
        root=tk.Tk();root.withdraw()
        views=object.__new__(CameraViews)
        views._sliders={n:tk.Scale(root,from_=-3,to=3,resolution=.001) for n in CameraViews.joint_names}
        views._joint_targets={'torso_lift':.2,'head_pan':-1.184,'head_tilt':.3}
        views.mode='auto';views._updating_sliders=False
        try:
            views._sync_sliders();views._joint_targets['torso_lift']=.7;views._sync_sliders()
            for name,slider in views._sliders.items():
                self.assertAlmostEqual(slider.get(),views._joint_targets[name],places=3)
                self.assertEqual(str(slider['state']),'disabled')
            views.mode='manual';views._sync_sliders()
            self.assertAlmostEqual(views._sliders['torso_lift'].get(),.7)
        finally:root.destroy()
