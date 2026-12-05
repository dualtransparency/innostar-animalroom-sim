"""Presentation translations must not alter saved plans or control messages."""
import copy
from pathlib import Path
import re
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from dengo_ui_text import ui_text, ui_title
from twin_presets import PRESETS, ROUTES
from twin_dashboard import MODEL_CAPABILITY_NOTE


class DengoTextTests(unittest.TestCase):
    def test_builtin_names_and_descriptions_are_english_without_plan_changes(self):
        before = copy.deepcopy((PRESETS, ROUTES))
        for item in PRESETS + ROUTES:
            self.assertIsNone(re.search(r'[\u4e00-\u9fff]', ui_title(item['title'])))
            self.assertIsNone(re.search(r'[\u4e00-\u9fff]', ui_text(item['subtitle'])))
        self.assertEqual((PRESETS, ROUTES), before)

    def test_custom_names_are_preserved_including_known_words(self):
        title = '我的路线：邀请同行 / 右臂 J5'
        self.assertEqual(ui_title(title), title)

    def test_capability_limit_and_raw_fault_remain_explicit(self):
        self.assertIn('Collision and dynamics are not validated', ui_text(MODEL_CAPABILITY_NOTE))
        self.assertEqual(ui_text('Speed: can0:1'), 'Speed: can0:1')
        original = '真机执行：已就绪，等待明确点击执行'
        self.assertEqual(ui_text(original), 'Execution: ready for an explicit Execute click')
        self.assertEqual(original, '真机执行：已就绪，等待明确点击执行')


if __name__ == '__main__':
    unittest.main()
