import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bringup import generate


def generate_launch_description():
    return generate('circle.yaml')
