"""Analyze raw sessions, select pairs, resize, and publish a YOLO export."""
import argparse
from pathlib import Path

import cv2
import yaml

from prepare_training_dataset import export_dataset, published_sessions
from process_data_duplicates import process
from process_data_rescaling import resize_session
from raw_dataAnalysis import CONFIG, analyze, load_all_manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--output", type=Path, help="Override the model_dataset output directory")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--session", action="append", help="Session directory name. Repeat to select more.")
    selection.add_argument("--current", action="store_true", help="Ingest the newest session with saved pairs")
    parser.add_argument("--workers", type=int, default=4, help="Worker threads for resizing")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    path = args.config.expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / Path(config.get("dataset_dir2") or config["dataset_dir"]).expanduser()).resolve()
    destination = (args.output or dataset.parent / "model_dataset").expanduser().absolute()
    published_sessions(destination)
    analysis = (path.parent / Path(config["analysis_dir"]).expanduser()).resolve()
    manifests = {manifest.parent.parent.name: manifest for manifest in load_all_manifest(dataset)}
    if args.current:
        candidates = [name for name, manifest in manifests.items() if manifest.stat().st_size > 0]
        if not candidates:
            parser.error(f"No session with saved pairs found under {dataset}")
        names = [max(candidates)]
    else:
        names = sorted(set(args.session or manifests))
    if not names or set(names) - manifests.keys():
        parser.error(f"No raw manifest found for one or more requested sessions under {dataset}")

    cv2.setNumThreads(1)
    for name in names:
        manifest = manifests[name]
        session = manifest.parent.parent
        print(f"{name}: raw analysis", flush=True)
        analyze(manifest, analysis, config)
        print(f"{name}: duplicate selection and processed audit", flush=True)
        process(session, analysis, config)
        print(f"{name}: resize to 640-pixel long edge", flush=True)
        resize_session(session, 640, args.workers)
    print("Exporting YOLO train, validation and test splits", flush=True)
    export_dataset(dataset, analysis, config, destination, names)


if __name__ == "__main__":
    main()
