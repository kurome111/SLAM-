"""Check diagnostic interpretation independently of ROS and a running simulator."""
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location("diagnose_mapping",
    Path(__file__).resolve().parents[1] / "scripts/diagnose_mapping.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MappingDiagnosticsTest(unittest.TestCase):
    def test_vins_reports_its_own_backend_and_events(self):
        report = module.Report()
        report.feed("[vins_fusion_node-5] Initialization finish!")
        report.feed("VINS loop accepted: current=75 previous=1")
        report.feed("VINS pose graph optimized")
        report.status = 1
        self.assertEqual((report.loops, report.graph_runs), (1, 1))
        text = report.render()
        self.assertIn("官方 VINS-Fusion", text)
        self.assertNotIn("全局 BA 0", text)
        self.assertNotIn("还没有新格式", text)

    def test_distinguishes_rebuild_from_global_correction(self):
        report = module.Report()
        report.feed("[mapper] Mapping diagnostics: rebuilt=1 reason=new_scan stored=20 new_scans=1 corrected_scans=0 changed_cells=50")
        self.assertEqual(report.mapping["corrected_scans"], "0")
        report.feed("[mapper] Mapping diagnostics: rebuilt=0 reason=unchanged stored=20")
        self.assertEqual(report.last_rebuild["changed_cells"], "50")
        self.assertTrue(any("无需重构" in s for s in report.findings()))

    def test_detects_ba_increasing_loop_residual_and_stale_path(self):
        report = module.Report()
        report.feed("Optimization diagnostics: event=2 ba=ran cost_before=20 cost_after=1 loop_translation_graph_m=0.01 loop_translation_final_m=0.20")
        report.set_mapping({"path_age_wall_s": "4.5", "waiting_for_pose": "10"})
        findings = "\n".join(report.findings())
        self.assertIn("全局 BA 后回环残差增大", findings)
        self.assertIn("超过 3 秒", findings)
        self.assertIn("对应时刻", findings)

    def test_legacy_log_does_not_invent_correction_measurements(self):
        report = module.Report()
        for line in ("Loop accepted: keyframe 1 <-> 2", "Global pose graph optimized 3 keyframes",
                     "Global BA finished", "Rebuilt occupancy map from 4 scans",
                     "Depth filter: raw=100 accepted=10 consistency_rejected=40 uncertainty_rejected=50"):
            report.feed(line)
        self.assertEqual((report.loops, report.graph_runs, report.ba_runs, report.rebuilds), (1, 1, 1, 1))
        self.assertFalse(report.optimization)
        self.assertIn("旧日志", report.render())
        self.assertIn("远墙", "\n".join(report.findings()))

    def test_rejected_ba_is_not_counted_as_accepted(self):
        report = module.Report()
        report.feed("Global BA finished: rejected_loop_regression")
        report.feed("Optimization diagnostics: event=1 ba=rejected_loop_regression")
        self.assertEqual(report.ba_runs, 0)
        self.assertIn("保留位姿图", "\n".join(report.findings()))

    def test_displays_archived_history_and_incremental_rebuild_work(self):
        report = module.Report()
        report.feed("Mapping diagnostics: rebuilt=1 reason=pose_correction+new_scan "
                    "stored=2501 resident_scans=2000 archived_scans=501 archive_bytes=2097152 "
                    "new_scans=1 corrected_scans=2 projected_scans=3 replayed_scans=2501 "
                    "replayed_votes=80000 dropped_pending=0 waiting_for_pose=15 missing_poses=0 "
                    "update_ms=12.25 rebuild_ms=8.25 elapsed_ms=20.75 incremental=0 path_age_wall_s=0.2")
        text = report.render()
        self.assertIn("历史观测 2501", text)
        self.assertIn("驻内存 2000 份，已归档 501 份", text)
        self.assertIn("2.00 MiB（2097152 字节）", text)
        self.assertIn("重新投影 3 份；顺序回放 2501 份 / 80000 格票", text)
        self.assertIn("位姿与历史更新 12.2 ms；网格重构 8.2 ms；地图更新总耗时 20.8 ms", text)
        self.assertIn("更新方式：历史顺序重放", text)
        self.assertIn("等待队列累计丢弃 0 份", text)
        self.assertNotIn("旧版丢弃计数", text)
        self.assertNotIn("历史容量", "\n".join(report.findings()))

    def test_legacy_capacity_exhaustion_is_reported_without_mislabeling_drop(self):
        report = module.Report()
        report.set_mapping({"stored": "2000", "new_scans": "0", "dropped": "112",
                            "reason": "unchanged", "elapsed_ms": "0.3"})
        text = report.render()
        self.assertIn("可能已耗尽历史容量", text)
        self.assertIn("旧版丢弃计数 112", text)
        self.assertIn("未区分等待队列溢出与历史容量拒收", text)
        self.assertIn("不含位姿与历史更新", text)
        self.assertNotIn("等待队列累计丢弃", text)
        self.assertNotIn("队列曾溢出", text)

    def test_new_storage_budget_is_not_mistaken_for_legacy_capacity(self):
        report = module.Report()
        report.set_mapping({"stored": "3000", "new_scans": "0", "dropped": "12",
                            "dropped_pending": "12", "resident_scans": "2000",
                            "archived_scans": "1000"})
        findings = "\n".join(report.findings())
        self.assertNotIn("耗尽历史容量", findings)
        self.assertIn("等待位姿的队列曾溢出", findings)

    def test_incremental_and_idle_work_are_distinguished(self):
        report = module.Report()
        report.set_mapping({"rebuilt": "1", "incremental": "1", "projected_scans": "1",
                            "replayed_scans": "1", "replayed_votes": "80"})
        self.assertIn("更新方式：增量追加", report.render())
        report.set_mapping({"rebuilt": "0", "incremental": "0", "projected_scans": "0",
                            "replayed_scans": "0", "replayed_votes": "0"})
        self.assertIn("更新方式：无网格更新", report.render())
        self.assertIn("重新投影 0 份；顺序回放 0 份 / 0 格票", report.render())

    def test_legacy_capacity_requires_all_three_indications(self):
        for values in ({"stored": "1999", "new_scans": "0", "dropped": "2"},
                       {"stored": "2000", "new_scans": "1", "dropped": "2"},
                       {"stored": "2000", "new_scans": "0", "dropped": "0"},
                       {"stored": "2000", "dropped": "2"}):
            with self.subTest(values=values):
                report = module.Report()
                report.set_mapping(values)
                self.assertNotIn("耗尽历史容量", "\n".join(report.findings()))

    def test_recent_tail_wait_is_not_a_tracking_failure(self):
        report = module.Report()
        report.status = 1
        report.set_mapping({"waiting_for_pose": "15", "missing_poses": "0",
                            "dropped_pending": "0", "path_age_wall_s": "0.2"})
        findings = "\n".join(report.findings())
        self.assertIn("少量尾部等待", findings)
        self.assertNotIn("跟踪已丢失", findings)
        self.assertNotIn("检查丢帧", findings)
        self.assertNotIn("持续积压", findings)

    def test_queue_pressure_and_missing_history_remain_visible(self):
        report = module.Report()
        report.set_mapping({"waiting_for_pose": "60", "missing_poses": "3",
                            "dropped_pending": "4", "path_age_wall_s": "1"})
        text = report.render()
        self.assertIn("持续积压", text)
        self.assertIn("部分历史深度没有对应时刻", text)
        self.assertIn("等待队列累计丢弃 4 份", text)
        self.assertNotIn("少量尾部等待", text)


if __name__ == "__main__":
    unittest.main()
