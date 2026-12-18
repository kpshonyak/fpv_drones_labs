import os
import sys

# Дозволяє запускати тести без colcon build: python3 -m pytest src/fpv_course/test
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
