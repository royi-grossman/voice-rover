import sys
from pathlib import Path

# Lets the tests run from a source checkout as well as from a colcon workspace.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
