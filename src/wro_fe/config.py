"""Load the YAML configuration files in <repo>/config (or $WRO_CONFIG_DIR)."""
from __future__ import annotations

import os
import pathlib
from dataclasses import dataclass

import yaml

DEFAULT_DIR = pathlib.Path(__file__).resolve().parents[2] / "config"


@dataclass
class Config:
    robot: dict
    field: dict
    dot_cards: dict
    vision: dict
    sequence: dict

    @classmethod
    def load(cls, directory: str | os.PathLike | None = None) -> "Config":
        d = pathlib.Path(directory or os.environ.get("WRO_CONFIG_DIR", DEFAULT_DIR))

        def rd(name: str) -> dict:
            return yaml.safe_load((d / name).read_text()) or {}

        return cls(rd("robot.yaml"), rd("field.yaml"), rd("dot_cards.yaml"),
                   rd("vision.yaml"), rd("mission_sequence.yaml"))
