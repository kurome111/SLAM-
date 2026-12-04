#!/usr/bin/env python3
"""Generate auditable compatibility copies; leave official source untouched."""
import difflib
import json
from pathlib import Path
import re
import sys

source, output = map(Path, sys.argv[1:3])
changes = []

def instrument(text, relative):
    """Add optional CSV taps to compatibility copies, never to official sources."""
    name = relative.as_posix()
    if name == 'vins_estimator/src/featureTracker/feature_tracker.cpp':
        text = '#include "diagnostics.h"\n' + text
        text = text.replace('    TicToc t_r;\n', '    ch13_diag::Frontend ch13_frontend(_cur_time, ids);\n    TicToc t_r;\n', 1)
        text = text.replace('        // reverse check\n',
            '        if (ch13_diag::enabled()) ch13_frontend.lk_valid = std::count(status.begin(), status.end(), 1);\n        // reverse check\n',1)
        marker = '            for(size_t i = 0; i < status.size(); i++)\n'
        at = text.index(marker, text.index('// reverse check'))
        text = text[:at] + ('            if (ch13_diag::enabled()) for (size_t i=0;i<status.size();++i)\n'
            '                if (status[i] && reverse_status[i]) ch13_frontend.fb_errors.push_back(distance(prev_pts[i], reverse_pts[i]));\n') + text[at:]
        text = text.replace('        for (int i = 0; i < int(cur_pts.size()); i++)',
            '        if (ch13_diag::enabled() && FLOW_BACK) ch13_frontend.fb_valid = std::count(status.begin(), status.end(), 1);\n        for (int i = 0; i < int(cur_pts.size()); i++)',1)
        text = text.replace('    return featureFrame;',
            '    ch13_frontend.finish(ids, ids_right, cur_pts, col, row);\n    return featureFrame;',1)
    if name == 'vins_estimator/src/estimator/estimator.cpp':
        text = '#include "diagnostics.h"\n' + text
        marker='void Estimator::inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity)\n{'
        assert marker in text
        text=text.replace(marker,marker+'\n    ch13_diag::imu(t, linearAcceleration, angularVelocity);',1)
        start=text.index('void Estimator::optimization()')
        end=text.index('void Estimator::slideWindow()',start)
        part=text[start:end]
        part=part.replace('    ceres::Problem problem;',
            '    ceres::Problem problem;\n    std::vector<ceres::ResidualBlockId> ch13_visual, ch13_inertial;',1)
        lines=[]
        for line in part.splitlines(True):
            if 'problem.AddResidualBlock(imu_factor,' in line and line.strip().endswith(');'):
                line=line.replace('problem.AddResidualBlock(', 'ch13_inertial.push_back(problem.AddResidualBlock(').replace(');', '));')
            elif ('problem.AddResidualBlock(f_td,' in line or 'problem.AddResidualBlock(f,' in line) and line.strip().endswith(');'):
                line=line.replace('problem.AddResidualBlock(', 'ch13_visual.push_back(problem.AddResidualBlock(').replace(');', '));')
            lines.append(line)
        part=''.join(lines)
        part=part.replace('    ceres::Solve(options, &problem, &summary);',
            '    ceres::Solve(options, &problem, &summary);\n    ch13_diag::backend(*this, problem, summary, ch13_visual, ch13_inertial);',1)
        text=text[:start]+part+text[end:]
        start=text.index('void Estimator::outliersRejection(')
        end=text.index('void Estimator::fastPredictIMU(',start)
        part=text[start:end]
        part=part.replace('    int feature_index = -1;', '    std::vector<double> ch13_errors;\n    int ch13_positive_depth=0, ch13_candidates=0;\n    int feature_index = -1;',1)
        part=part.replace('        double depth = it_per_id.estimated_depth;',
            '        double depth = it_per_id.estimated_depth;\n        if (ch13_diag::enabled()) { ++ch13_candidates; if (std::isfinite(depth) && depth>0) ++ch13_positive_depth; }',1)
        part=part.replace('        double ave_err = err / errCnt;',
            '        double ave_err = err / errCnt;\n        if (ch13_diag::enabled()) ch13_errors.push_back(ave_err);',1)
        close=part.rfind('}')
        part=part[:close]+'    ch13_diag::outliers(Headers[frame_count], ch13_errors, removeIndex.size(), ch13_positive_depth, ch13_candidates);\n'+part[close:]
        text=text[:start]+part+text[end:]
    if name == 'vins_estimator/src/rosNodeTest.cpp':
        text = '#include "diagnostics.h"\n' + text
        text=text.replace('    img0_buf.push(img_msg);',
            '    ch13_diag::arrival(ros::seconds(img_msg->header.stamp), img0_buf.size());\n    img0_buf.push(img_msg);',1)
        text=text.replace('                if(time0 < time1 - 0.003)',
            '                ch13_diag::sync(time0, time1-time0, time0 < time1-0.003, time0 > time1+0.003);\n                if(time0 < time1 - 0.003)',1)
    if name == 'loop_fusion/src/pose_graph.cpp':
        text = '#include <cstdlib>\n' + text
        marker='        // write keypoints, brief_descriptors'
        assert marker in text
        text=text.replace(marker,
            '        if (std::getenv("CH13_COMPACT_GRAPH")) continue; // Retain optimized poses, omit reloadable descriptor cache.\n'+marker,1)
    return text
for directory in ("vins_estimator/src", "camera_models/src", "camera_models/include", "loop_fusion/src"):
    for original in sorted((source / directory).rglob("*")):
        if not original.is_file():
            continue
        relative = original.relative_to(source)
        target = output / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        data = original.read_bytes()
        if original.suffix in (".h", ".hpp", ".cpp", ".cc"):
            before = data.decode()
            text = before
            expression = r"([a-zA-Z_]\w*(?:(?:->|\.)[a-zA-Z_]\w*(?:\([^()]*\))?|\[[^\]]+\])*)\.toSec\(\)"
            text = re.sub(expression, r"ros::seconds(\1)", text)
            text = text.replace("::ConstPtr", "::ConstSharedPtr").replace("::Ptr", "::SharedPtr")
            if relative.as_posix().endswith("utility/visualization.h"):
                text = text.replace("#include <tf/transform_broadcaster.h>", "// TF is owned by the ROS 2 mapping adapter.")
            if relative.as_posix() == "vins_estimator/src/utility/visualization.cpp":
                start = text.index("    static tf::TransformBroadcaster br;")
                end = text.index("    nav_msgs::Odometry odometry;", start)
                text = text[:start] + "    // No upstream world/body TF: robot TF has one authority.\n" + text[end:]
            if relative.as_posix() in ("vins_estimator/src/estimator/estimator.cpp", "vins_estimator/src/rosNodeTest.cpp", "loop_fusion/src/pose_graph.cpp", "loop_fusion/src/pose_graph_node.cpp"):
                text = re.sub(r"while\s*\(\s*(?:1|true)\s*\)", "while (ros::ok())", text)
            if relative.as_posix() in ("vins_estimator/src/rosNodeTest.cpp", "loop_fusion/src/pose_graph_node.cpp"):
                text = text.replace("    ros::init(", "    setvbuf(stdout, nullptr, _IOLBF, 0);\n    ros::init(")
            if relative.as_posix() == "vins_estimator/src/estimator/estimator.cpp":
                text = text.replace("if (MULTIPLE_THREAD)\n    {\n        processThread.join();", "if (processThread.joinable())\n    {\n        processThread.join();")
                text = text.replace("            mBuf.lock();\n            if(USE_IMU)", "            if (!ros::ok()) return;\n            mBuf.lock();\n            if(USE_IMU)")
            if relative.as_posix() == "vins_estimator/src/rosNodeTest.cpp":
                text = text.replace("std::mutex m_buf;", "std::mutex m_buf;\ndouble sensor_ready_time = -1;\ndouble startup_warmup = 1.0;")
                for name in ("img0", "img1"):
                    marker = f"    {name}_buf.push(img_msg);"
                    text = text.replace(marker,
                        "    if (USE_IMU && (sensor_ready_time < 0 || ros::seconds(img_msg->header.stamp) < sensor_ready_time)) { m_buf.unlock(); return; }\n" + marker)
                marker = "    double t = ros::seconds(imu_msg->header.stamp);"
                text = text.replace(marker, marker + "\n    m_buf.lock();\n    if (sensor_ready_time < 0) sensor_ready_time = t + startup_warmup;\n    const bool ready = t >= sensor_ready_time;\n    m_buf.unlock();\n    if (!ready) return;")
                text = text.replace('    ros::NodeHandle n("~");', '    ros::NodeHandle n("~");\n    startup_warmup = ros::node()->declare_parameter<double>("startup_warmup_seconds", 1.0);')
                text = text.replace("    ros::spin();", "    ros::spin();\n    if (sync_thread.joinable()) sync_thread.join();\n    if (estimator.processThread.joinable()) estimator.processThread.join();\n    ros::cleanup();")
            if relative.as_posix() == "loop_fusion/src/pose_graph.cpp":
                text = text.replace("t_optimization.detach();", "stopOptimization();")
                text = text.replace("        if (cur_kf->findConnection(old_kf))\n        {", "        if (cur_kf->findConnection(old_kf))\n        {\n            ROS_INFO(\"VINS loop accepted: current=%d previous=%d\", cur_kf->index, loop_index);")
                text = text.replace("            updatePath();", "            updatePath();\n            ROS_INFO(\"VINS pose graph optimized\");")
            if relative.as_posix() == "loop_fusion/src/pose_graph.h":
                text = text.replace("\t~PoseGraph();", "\t~PoseGraph();\n    void stopOptimization() { if (t_optimization.joinable()) t_optimization.join(); }")
            if relative.as_posix() == "loop_fusion/src/pose_graph_node.cpp":
                text = text.replace('"/../support_files/', '"/support_files/')
                text = text.replace("    keyboard_command_process = std::thread(command);", "    // Keyboard stdin is unavailable under launch; save automatically on shutdown.")
                text = text.replace("    ros::spin();", "    ros::spin();\n    fprintf(stderr, \"VINS stopping measurement thread\\n\");\n    if (measurement_process.joinable()) measurement_process.join();\n    fprintf(stderr, \"VINS stopping optimization thread\\n\");\n    posegraph.stopOptimization();\n    fprintf(stderr, \"VINS saving pose graph\\n\");\n    posegraph.savePoseGraph();\n    fprintf(stderr, \"VINS saved pose graph\\n\");\n    ros::cleanup();")
            text = instrument(text, relative)
            if text != before:
                changes.extend(difflib.unified_diff(before.splitlines(True), text.splitlines(True), fromfile=str(relative), tofile=str(relative)))
            data = text.encode()
        if not target.exists() or target.read_bytes() != data:
            target.write_bytes(data)
(output / "ros2_compatibility.patch").write_text("".join(changes))
print(f"Prepared official sources in {output}; compatibility diff recorded")
