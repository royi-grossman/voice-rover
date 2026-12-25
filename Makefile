# Everything runs in Docker. GPU=1 adds GPU rendering (Docker Desktop with an NVIDIA card).
COMPOSE := docker compose -f compose.yaml $(if $(GPU),-f compose.gpu.yaml)
export ARM := $(if $(ARM),true,false)
RUN := $(COMPOSE) run --rm dev
COLCON := --base-paths src --build-base /colcon/build --install-base /colcon/install

.PHONY: image build shell sim demo down test lint check clean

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

down:
	$(COMPOSE) --profile demo --profile sim down

test: build
	$(RUN) bash -c "colcon test $(COLCON) && colcon test-result --test-result-base /colcon/build --verbose"

lint:
	$(RUN) ruff check src

# Goals through unmapped space, judged against ground truth. Results in out/nav_check.
check: build
	$(RUN) ros2 run rover_benchmark nav_check --out out/nav_check

clean:
	$(COMPOSE) down --volumes
