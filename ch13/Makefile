BUILD_DIR ?= build
BUILD_JOBS ?= 2
CONFIG ?= config/euroc_headless.yaml
DATASET ?= V1_01_easy/mav0
OUTPUT ?= output_headless
MAX_FRAMES ?= -1
ABLATION_OUTPUT ?= output_ablation_fair

.PHONY: configure build test run evaluate report ablation ros-build ros-demo ros-sim

configure:
	cmake -S . -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=Release

build: configure
	cmake --build $(BUILD_DIR) -j$(BUILD_JOBS)

test: build
	ctest --test-dir $(BUILD_DIR) --output-on-failure

run: build
	./bin/run_stereo_slam \
		--config_file=$(CONFIG) \
		--dataset_dir=$(DATASET) \
		--output_dir=$(OUTPUT) \
		--max_frames=$(MAX_FRAMES) \
		--set=dense.output_path=$(OUTPUT)/dense_mesh.ply

evaluate:
	python3 tools/evaluate_euroc.py \
		--trajectory $(OUTPUT)/trajectory.txt \
		--dataset $(DATASET) \
		--aligned-output $(OUTPUT)/trajectory_aligned.txt \
		--json-output $(OUTPUT)/metrics.json \
		--report-dir $(OUTPUT)/report

report: run evaluate

ablation: build
	python3 tools/run_ablation.py \
		--config $(CONFIG) \
		--dataset $(DATASET) \
		--output-root $(ABLATION_OUTPUT) \
		--max-frames $(MAX_FRAMES)

ros-build:
	bash -lc 'source /opt/ros/humble/setup.bash && \
		colcon --log-base ros2_log build \
		--base-paths . --build-base ros2_build \
		--install-base ros2_install --packages-select myslam \
		--cmake-args -DCMAKE_BUILD_TYPE=Release'

ros-demo: ros-build
	bash -lc 'export ROS_LOG_DIR=$(CURDIR)/ros2_runtime_logs; \
		source /opt/ros/humble/setup.bash && \
		source $(CURDIR)/ros2_install/setup.bash && \
		ros2 launch myslam euroc_demo.launch.py \
		dataset_dir:=$(abspath $(DATASET)) use_rviz:=true'

ros-sim: ros-build
	bash -lc 'export ROS_LOG_DIR=$(CURDIR)/ros2_runtime_logs; \
		source /opt/ros/humble/setup.bash && \
		source $(CURDIR)/ros2_install/setup.bash && \
		ros2 launch myslam gazebo_nav2.launch.py'
