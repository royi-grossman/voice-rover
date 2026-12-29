# Everything runs in Docker. GPU=1 adds GPU rendering (Docker Desktop with an NVIDIA card).
COMPOSE := docker compose -f compose.yaml $(if $(GPU),-f compose.gpu.yaml)
export ARM := $(if $(ARM),true,false)
export MAP
# KIDNAP=1: notice a surprise move and find the place again.
export KIDNAP := $(if $(KIDNAP),true,false)
# SENSOR_WATCH=1: stop or slow down when a sensor goes silent.
export SENSOR_WATCH := $(if $(SENSOR_WATCH),true,false)
# GERMAN=1: commands and answers in German.
export ROVER_LANGUAGE := $(if $(GERMAN),de,en)
export GERMAN := $(if $(GERMAN),true,false)
RUN := $(COMPOSE) run --rm dev
COLCON := --base-paths src --build-base /colcon/build --install-base /colcon/install

.PHONY: image build shell sim demo fleet rviz save-map down test lint check detailed clean

image:
	$(COMPOSE) build dev

build: image
	$(RUN) colcon build $(COLCON) --symlink-install

shell:
	$(RUN) bash

sim: build
	$(COMPOSE) --profile sim up sim

# Everything, with the operator console on http://localhost:8080. GPU=1 renders on the GPU and shows
# the detailed warehouse; WORLD_QUALITY=low or high overrides the choice. LAYOUT=warehouse_large
# shows the large warehouse.
# ARM=1 adds the robot arm and the table with its boxes, in either warehouse.
demo: image
	$(COMPOSE) --profile demo up --build demo console

# Two robots in the large warehouse on one map. "Robot two, go to area B", "send a robot to area C".
# The console shows what robot one sees; VIEW=robot_2 shows the other one.
fleet: image
	$(COMPOSE) --profile fleet up --build fleet console

# While the demo runs: keep its map as out/maps/NAME. Start on it again with: make demo MAP=NAME
save-map:
	$(COMPOSE) exec demo entrypoint.sh ros2 run rover_maps maps save $(NAME)

# While the demo runs: RViz beside it, on this computer's screen. Needs an X server: any Linux
# desktop, or on Windows this in WSL 2 with X_SOCKET=/run/desktop/mnt/host/wslg/.X11-unix DISPLAY=:0
rviz:
	$(COMPOSE) --profile demo --profile rviz run --rm --no-deps rviz

down:
	$(COMPOSE) --profile demo --profile fleet --profile sim down

test: build
	$(RUN) bash -c "colcon test $(COLCON) && colcon test-result --test-result-base /colcon/build --verbose"

lint:
	$(RUN) ruff check src

# Goals through unmapped space, judged against ground truth. Results in out/nav_check.
check: build
	$(RUN) ros2 run rover_benchmark nav_check --out out/nav_check

# The checks in the detailed world, one after the other, with a table at the end: GPU=1 make detailed.
# ONLY="green-box follow-1" runs some of them, REPEAT=3 each three times. The plain checks run on
# GitHub (workflow "Checks").
detailed: build
	$(RUN) ros2 run rover_benchmark check_round detailed --only "$(ONLY)" --repeat $(or $(REPEAT),1) \
		--out $(or $(OUT),out/round)

clean:
	$(COMPOSE) down --volumes
