"""Persistent physical labels, using temporary files and a fake RS485 bus only."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from distance_mapping import load_distance_mapping, validate_distance_mapping, LEGACY_ADDRESSES
import distance_telemetry


class DistanceMappingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name); self.path = self.root/'mapping.json'
        self.evidence = self.root/'observations.json'; self.evidence.write_text('{"test":"offline fixture"}')
        self.document = dict(schema_version=1, kind='distance_direction_mapping',
            addresses={'front':82,'right':81,'rear':84,'left':83}, physical_verified=True,
            source='Offline fixture, no physical verification claimed', evidence_path=str(self.evidence))

    def save(self, document=None):
        self.path.write_text(json.dumps(self.document if document is None else document))

    def test_absent_config_keeps_legacy_labels_explicitly_unverified(self):
        result=load_distance_mapping(self.path)
        self.assertEqual(result['addresses'],LEGACY_ADDRESSES)
        self.assertIs(result['physical_verified'],False)
        self.assertEqual(result['source'],'legacy_repo')

    def test_verified_mapping_and_evidence_are_preserved_not_reordered(self):
        self.save(); result=load_distance_mapping(self.path)
        self.assertEqual(result['addresses'],self.document['addresses'])
        self.assertTrue(result['physical_verified']);self.assertEqual(result['evidence_path'],str(self.evidence))
        self.assertEqual(len(result['mapping_sha256']),64)
        result['addresses']['front']=99
        self.assertEqual(load_distance_mapping(self.path)['addresses']['front'],82)

    def test_relative_evidence_uses_supplied_project_root(self):
        self.document['evidence_path']='observations.json';self.save()
        self.assertEqual(load_distance_mapping(self.path,evidence_root=self.root)['evidence_path'],str(self.evidence))

    def test_corrupt_config_never_falls_back_to_legacy(self):
        for raw in ('{broken','[]','{"schema_version": NaN}','{}'+' '*16385):
            with self.subTest(raw=raw[:30]):
                self.path.write_text(raw)
                with self.assertRaisesRegex(ValueError,'Invalid distance direction mapping'):
                    load_distance_mapping(self.path)

    def test_bijection_identity_and_evidence_fields_are_required(self):
        bad = [dict(physical_verified=False),dict(physical_verified=1),dict(source=''),
               dict(evidence_path=''),dict(schema_version=True),dict(kind='different'),
               dict(addresses={'front':81,'right':81,'rear':83,'left':84}),
               dict(addresses={'front':'0x51','right':82,'rear':83,'left':84}),
               dict(addresses={'front':81,'right':82,'rear':83}),
               dict(addresses={'front':81,'right':82,'rear':83,'left':85})]
        for change in bad:
            with self.subTest(change=change):
                with self.assertRaises(ValueError):validate_distance_mapping(dict(self.document,**change))
        before=copy.deepcopy(self.document);validate_distance_mapping(self.document)
        self.assertEqual(before,self.document)

    def test_missing_or_empty_evidence_rejects_installed_config(self):
        self.save();self.evidence.unlink()
        with self.assertRaises(ValueError):load_distance_mapping(self.path)
        self.evidence.write_text('')
        with self.assertRaises(ValueError):load_distance_mapping(self.path)

    def test_invalid_config_reports_offline_before_opening_bus(self):
        self.path.write_text('{invalid'); output=self.root/'distance.json'
        with patch.object(distance_telemetry,'DistanceBus') as bus:
            with self.assertRaisesRegex(ValueError,'Invalid distance direction mapping'):
                distance_telemetry.main(['--output',str(output),'--mapping',str(self.path),'--duration','.01'])
            bus.assert_not_called()
        final=json.loads(output.read_text())
        self.assertFalse(final['online']);self.assertFalse(final['direction_mapping_verified'])
        self.assertIn('Invalid distance direction mapping',final['reason'])

    def test_collector_samples_verified_direction_addresses_and_retains_metadata(self):
        self.save();output=self.root/'distance.json'; calls=[];records=[]
        class Bus:
            port='fake-bus'
            def sample(self,address):
                calls.append(address);return {'status':'valid','valid':True,'address':address}
            def close(self):pass
        with patch.object(distance_telemetry,'DistanceBus',Bus),patch.object(distance_telemetry,'write_json',side_effect=lambda p,r:records.append(copy.deepcopy(r))):
            distance_telemetry.main(['--output',str(output),'--mapping',str(self.path),'--duration','.01'])
        self.assertEqual(calls,[82,81,84,83])
        current=[r for r in records if r.get('online')][0]
        self.assertTrue(current['direction_mapping_verified']);self.assertEqual(current['sensors']['front']['address'],82)
        self.assertEqual(current['direction_mapping_evidence'],str(self.evidence))
        self.assertFalse(records[-1]['online'])


if __name__=='__main__':unittest.main()
