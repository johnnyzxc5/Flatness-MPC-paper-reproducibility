"""Shared explicit input/output paths for supplementary numerical diagnostics."""
from pathlib import Path
import argparse


def context():
    parser = argparse.ArgumentParser()
    parser.add_argument('--campaign', type=Path, required=True)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    campaign, data, out = [p.resolve() for p in [args.campaign, args.data, args.out]]
    assert (campaign/'finished.json').is_file(), 'Generate the complete campaign first.'
    assert (data/'metricas_recibidas_232.csv').is_file(), 'Run python reproduce.py analyze first.'
    assert root != out and root/'reference' not in out.parents and out != root/'reference'
    out.mkdir(parents=True, exist_ok=True)
    return root, campaign, data, out
