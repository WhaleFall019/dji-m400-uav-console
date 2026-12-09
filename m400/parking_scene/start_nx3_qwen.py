"""Explicitly connect to the preserved NX3 configuration."""
from pathlib import Path
from start_model import main

if __name__ == '__main__':
    main(Path(__file__).resolve().parent/'nx3-model.json')
