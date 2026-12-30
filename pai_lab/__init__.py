"""MuJoCo simulation infrastructure for PAI-001."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "vendor/booster_assets"
DEPLOY = ROOT / "vendor/booster_deploy"
XML = ASSETS / "robots/T2/T2_31dof/T2_31dof.xml"
