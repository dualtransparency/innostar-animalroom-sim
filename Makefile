PYTHON ?= .venv/bin/python
BLENDER ?= blender
RUN = env -u PYTHONPATH -u PYTHONHOME $(PYTHON)
.PHONY: test doctor monkey dog smoke rebuild blender-monkey blender-dog
test:
	MUJOCO_GL=egl $(RUN) -m unittest discover -s tests -v
doctor:
	MUJOCO_GL=egl $(RUN) -m sim.doctor --render
monkey:
	bash scripts/launch.sh monkey
dog:
	bash scripts/launch.sh dog
smoke:
	MUJOCO_GL=egl $(RUN) -m sim.run_inspection --headless --max-targets 2 --capture-evidence --output artifacts/smoke-monkey
	MUJOCO_GL=egl $(RUN) -m sim.run_dog_inspection --headless --max-targets 2 --capture-evidence --output artifacts/smoke-dog
rebuild:
	$(RUN) robot/build_robot.py
	$(RUN) scripts/build_scene.py
	$(RUN) scripts/build_dog_scene.py
	$(RUN) scripts/export_environments.py
blender-monkey:
	$(BLENDER) -b --python scripts/build_blender.py -- --scene assets/scene.json --blend artifacts/monkey.blend --glb artifacts/monkey.glb --artifacts artifacts/blender-monkey
blender-dog:
	$(BLENDER) -b --python scripts/build_blender.py -- --scene assets/dogroom/scene.json --blend artifacts/dog.blend --glb artifacts/dog.glb --artifacts artifacts/blender-dog
