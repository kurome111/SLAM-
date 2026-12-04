#!/usr/bin/env python3
import argparse
import contextlib
import csv
import importlib.util
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest

PROJECT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT/'tools'))
from storage_manager import storage_main,restore
from diagnostics_report import summarize_run

class ExperimentToolsTests(unittest.TestCase):
    def test_retention_requires_apply_and_preserves_protected_runs(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);runs=root/'runs';runs.mkdir()
            for name,pinned,active in [('old',False,False),('pinned',True,False),('active',False,True)]:
                p=runs/name;p.mkdir();(p/'data').write_text('preserve me')
                (p/'manifest.json').write_text(json.dumps(dict(schema='ch13-run-v1',status='complete',created_at=name,pinned=pinned)))
                if active:(p/'.active').write_text('1')
            foreign=runs/'foreign';foreign.mkdir();(foreign/'unique').write_text('not managed')
            a=argparse.Namespace(root=runs,keep_last=0,prune=True,apply=False,restore_cache=None)
            with contextlib.redirect_stdout(io.StringIO()):storage_main(a,root)
            self.assertTrue((runs/'old/data').exists())
            a.apply=True
            with contextlib.redirect_stdout(io.StringIO()):storage_main(a,root)
            self.assertFalse((runs/'old').exists())
            for name in ['pinned','active','foreign']:self.assertTrue((runs/name).exists())

    def test_cache_restore_rejects_path_escape_before_writing(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);blob=b'bad'
            import hashlib
            (p/'keyframe-cache.manifest.json').write_text(json.dumps({'../escape':dict(size=3,sha256=hashlib.sha256(blob).hexdigest())}))
            with tarfile.open(p/'keyframe-cache.tar.gz','w:gz') as t:
                info=tarfile.TarInfo('../escape');info.size=3;t.addfile(info,io.BytesIO(blob))
            with self.assertRaises(RuntimeError):restore(p)
            self.assertFalse((p.parent/'escape').exists())

    def test_report_preserves_units_and_marks_missing_measurements(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);diag=root/'V1_02_medium/imu/diagnostics';diag.mkdir(parents=True)
            (diag/'geometry.csv').write_text('stamp_s,evaluated_tracks,rejected_tracks,positive_depth_tracks,candidate_tracks,mean_track_reprojection_p95_normalized\n1,10,2,9,10,0.003\n')
            path=summarize_run(root)
            self.assertTrue(path.is_file())
            data=json.loads((root/'diagnostics_summary.json').read_text())
            ratio=next(x for x in data['metrics'] if x['metric']=='rejected_ratio')
            self.assertAlmostEqual(ratio['mean'],.2)
            self.assertIn('V1_02_medium/imu/backend.csv',data['not_recorded'])
            reproj=next(x for x in data['metrics'] if 'reprojection' in x['metric'])
            self.assertEqual(reproj['unit'],'normalized')

    def test_rpe_excludes_intervals_crossing_pose_gaps(self):
        import numpy as np
        path=PROJECT/'tools/euroc/analyze_euroc.py'
        spec=importlib.util.spec_from_file_location('euroc_analysis_test',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        truth_t=np.arange(0,3.001,.1);t=np.r_[np.arange(0,1.001,.1),np.arange(2,3.001,.1)]
        def trajectory(times):
            a=np.repeat(np.eye(4)[None],len(times),axis=0);a[:,0,3]=times;return a
        metrics,_,details,_,_=m.score(t,trajectory(t),truth_t,trajectory(truth_t))
        self.assertFalse(any(abs(x-1)<.01 for x in details['rpe_times']))
        self.assertTrue(any(abs(x)<.01 for x in details['rpe_times']))
        self.assertAlmostEqual(metrics['rpe_1s_translation_m']['rmse'],0)

    def test_empty_graph_is_marked_as_identity_fallback(self):
        import numpy as np
        path=PROJECT/'tools/euroc/analyze_euroc.py'
        spec=importlib.util.spec_from_file_location('euroc_short_test',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        with tempfile.TemporaryDirectory() as d:
            graph=Path(d)/'pose_graph.txt';graph.touch()
            poses=np.repeat(np.eye(4)[None],3,axis=0);poses[:,0,3]=[0,1,2]
            fixed,t,c,loops=m.corrected_trajectory(np.array([1.,2.,3.]),poses,graph)
            np.testing.assert_array_equal(fixed,poses)
            np.testing.assert_array_equal(c,np.eye(4)[None])
            self.assertEqual(loops,0)

if __name__=='__main__':unittest.main()
