# Everything runs in Docker. GPU=1 adds GPU rendering (Docker Desktop with an NVIDIA card).
COMPOSE := docker compose -f compose.yaml $(if $(GPU),-f compose.gpu.yaml)
RUN := $(COMPOSE) run --rm dev
COLCON := --base-paths src --build-base /colcon/build --install-base /colcon/install

.PHONY: image build shell sim test lint check clean

image:
	$(COMPOSE) build dev

build: image
	$(RUN) colcon build $(COLCON) --symlink-install

shell:
	$(RUN) bash

sim: build
	$(COMPOSE) --profile sim up sim

test: build
	$(RUN) bash -c "colcon test $(COLCON) && colcon test-result --test-result-base /colcon/build --verbose"

lint:
	$(RUN) ruff check src

# Three goals through unmapped space, judged against ground truth. Results in out/nav_check.
check: build
	$(RUN) ros2 run rover_benchmark nav_check --out out/nav_check

clean:
	$(COMPOSE) down --volumes
