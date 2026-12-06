"""Index representative raw pairs after duplicate processing."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from raw_dataAnalysis import (
    COMBINED_NEAR, CONFIG, FLAGGED_NEAR, NEAR_REVIEW, annotation_foreground, audit, instance_map_path,
    inventory, raw_annotation_path, reduced, unpack, write_jsonl,
)

REPORT = "duplicate_processing.json"


def read_rows(path):
    with path.open(encoding="utf-8") as lines:
        return [json.loads(line) for line in lines]


def exact_signature(row, images, masks):
    image = cv2.imread(str(images[row]), cv2.IMREAD_COLOR)
    mask = cv2.imread(str(masks[row]), cv2.IMREAD_UNCHANGED)
    if image is None or mask is None:
        raise ValueError(f"Cannot confirm exact duplicate: {row}")
    return image.shape, mask.shape, mask.dtype, hashlib.sha256(image).digest(), hashlib.sha256(mask).digest()


def frame_distance(stem, reference, images, masks, row, edge):
    image = cv2.imread(str(images[stem]), cv2.IMREAD_COLOR)
    mask = annotation_foreground(cv2.imread(str(masks[stem]), cv2.IMREAD_UNCHANGED), row)
    if image is None or mask is None:
        raise ValueError(f"Cannot rank near duplicate: {stem}")
    rgb = reduced(image, edge, cv2.INTER_AREA)
    foreground = cv2.compare(reduced(mask, edge, cv2.INTER_AREA), 0, cv2.CMP_GT)
    old_rgb, old_foreground = reference
    union = cv2.bitwise_or(foreground, old_foreground)
    area = cv2.countNonZero(union)
    if not area:
        return cv2.norm(rgb, old_rgb, cv2.NORM_L1) / rgb.size
    appearance = cv2.norm(rgb, old_rgb, cv2.NORM_L1, mask=union) / (3 * area)
    shape_change = cv2.countNonZero(cv2.bitwise_xor(foreground, old_foreground)) / area
    return appearance + 255 * shape_change


def select_near(near, canonical, images, masks, rows, edge, retention):
    parents = {}

    def root(stem):
        while stem in parents:
            stem = parents[stem]
        return stem

    for stem, match in near.items():
        anchor = canonical.get(match["reference"], match["reference"])
        if anchor not in images:
            raise ValueError(f"Missing duplicate reference: {anchor}")
        left, right = root(stem), root(anchor)
        if left != right:
            parents[left] = right

    groups = defaultdict(list)
    for stem in near:
        groups[root(stem)].append(stem)
    selected = {stem for stem in near if set(rows[stem]["class_ids"]) == {0}}
    ranked_by_camera = defaultdict(list)
    details = []
    for root_stem, candidates in sorted(groups.items()):
        members = set(candidates) | {root_stem} | {
            canonical.get(near[stem]["reference"], near[stem]["reference"]) for stem in candidates
        }
        anchors = sorted(members - near.keys())
        anchor = anchors[0] if anchors else root_stem
        candidates_for_ranking = sorted(set(candidates) - selected)
        scores = {stem: None for stem in candidates}
        if candidates_for_ranking:
            image = cv2.imread(str(images[anchor]), cv2.IMREAD_COLOR)
            mask = annotation_foreground(cv2.imread(str(masks[anchor]), cv2.IMREAD_UNCHANGED), rows[anchor])
            if image is None or mask is None:
                raise ValueError(f"Cannot read cluster reference: {anchor}")
            reference = (reduced(image, edge, cv2.INTER_AREA),
                         cv2.compare(reduced(mask, edge, cv2.INTER_AREA), 0, cv2.CMP_GT))
            for stem in candidates_for_ranking:
                score = frame_distance(stem, reference, images, masks, rows[stem], edge)
                scores[stem] = score
                ranked_by_camera[rows[stem]["camera_id"]].append((score, stem))
        details.append({"reference": anchor, "unflagged_references": anchors,
                        "candidates": sorted(candidates), "scores": scores})

    quotas = {}
    for camera, candidates in sorted(ranked_by_camera.items()):
        rate = retention[camera]
        count = math.ceil(len(candidates) * rate)
        selected.update(stem for _, stem in sorted(candidates, key=lambda pair: (-pair[0], pair[1]))[:count])
        quotas[camera] = {"rate": rate, "foreground_candidates": len(candidates), "foreground_retained": count}
    for group in details:
        scores = group.pop("scores")
        group["retained"] = [{"stem": stem, "distance": scores[stem]}
                             for stem in group["candidates"] if stem in selected]
    return selected, details, quotas


def plot_distribution(manifest, classes, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    counts = Counter(class_id for row in read_rows(manifest)
                     for class_id in set(row["class_ids"]))
    names = [entry["name"].replace("_", " ") for entry in classes.values()]
    values = [counts[class_id] for class_id in classes]
    fig, axis = plt.subplots(figsize=(10, 4), layout="constrained")
    bars = axis.bar(names, values)
    axis.bar_label(bars)
    axis.set(title="Class distribution after duplicate processing", ylabel="Images containing class")
    axis.tick_params(axis="x", labelrotation=25)
    fig.savefig(output / "class_distribution.png", dpi=150)
    plt.close(fig)
    return dict(zip(classes, values))


def process(session, analysis_root, config):
    raw = session / "raw_dataset"
    manifest = raw / "manifest.jsonl"
    if not manifest.is_file():
        print(f"{session.name}: no capture manifest, skipped", flush=True)
        return
    analysis = analysis_root / session.name
    raw_report = analysis / "raw_dataset_analysis"
    report_path = raw_report / "imageCharacteristics_analysis" / "Image_characteristics.yaml"
    if not report_path.is_file():
        raise FileNotFoundError(f"Run raw_dataAnalysis.py first for {session.name}")
    report = yaml.load(report_path.read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))

    rows = read_rows(manifest)
    by_stem = {Path(row["image"]).stem: row for row in rows}
    images = inventory(raw, "images", ".jpg")
    masks = {stem: raw_annotation_path(raw, row) for stem, row in by_stem.items()}
    if any(not mask.is_file() for mask in masks.values()):
        raise ValueError(f"Missing raw annotation for {session.name}")
    if len(by_stem) != len(rows) or by_stem.keys() != images.keys() or by_stem.keys() != masks.keys():
        raise ValueError(f"Raw manifest and pair inventory disagree for {session.name}")
    if any(row["image"] != images[stem].name or row["mask"] != masks[stem].name
           for stem, row in by_stem.items()):
        raise ValueError(f"Invalid pair filenames in {manifest}")

    results = analysis / "processed_nearduplicates_analysis"
    previous_report = results / REPORT
    previous = json.loads(previous_report.read_text()) if previous_report.is_file() else {}
    canonical = dict(previous.get("exact_duplicate_references", {}))
    flagged_path = session / NEAR_REVIEW / FLAGGED_NEAR
    if not flagged_path.is_file():
        raise FileNotFoundError(f"Run raw_dataAnalysis.py to create {flagged_path}")
    near = {}
    for item in read_rows(flagged_path):
        stem = Path(item["image"]).stem
        reference = Path(item["reference"]).stem
        row = by_stem.get(stem)
        if (stem in near or row is None or reference not in images or reference == stem
                or Path(item["image"]) != images[stem].resolve()
                or Path(item["mask"]) != masks[stem].resolve()
                or Path(item["reference"]) != images[reference].resolve()
                or item["camera_id"] != row["camera_id"]
                or item["class_ids"] != row["class_ids"]):
            raise ValueError(f"Stale or invalid near-duplicate row for {stem} in {flagged_path}")
        near[stem] = {"reference": reference}
    exact_matches = {
        Path(item["image"]).stem: Path(item["reference"]).stem
        for item in report["exact_pairs"]["matches"] if not item["class_conflict"]
    }
    # Earlier audits also recorded decoded-pixel repeats, including differently encoded files.
    old_report = raw_report / "summary.json"
    if old_report.is_file():
        old_flags = json.loads(old_report.read_text())["flags"]["nearduplicates_data"]
        exact_matches.update({stem: item["reference"] for stem, item in old_flags.items()
                              if stem in by_stem and item["match"] == "exact_decoded_pair"})
    if (near.keys() | exact_matches.keys()) - by_stem.keys() - canonical.keys():
        raise ValueError(f"Duplicate report refers to unknown pairs in {session.name}")
    canonical.update(exact_matches)

    for stem in list(canonical):
        reference = canonical[stem]
        seen = {stem}
        while reference in canonical:
            if reference in seen:
                raise ValueError(f"Cyclic exact-duplicate references: {stem}")
            seen.add(reference)
            reference = canonical[reference]
        canonical[stem] = reference

    exact = canonical.keys() & by_stem.keys()
    signatures = {}
    for stem in sorted(exact):
        reference = canonical[stem]
        if reference not in by_stem or set(by_stem[stem]["class_ids"]) != set(by_stem[reference]["class_ids"]):
            raise ValueError(f"An exact duplicate conflicts with its reference: {stem}")
        for candidate in (stem, reference):
            if candidate not in signatures:
                signatures[candidate] = exact_signature(candidate, images, masks)
        if signatures[stem] != signatures[reference]:
            raise ValueError(f"Refusing to remove a nonidentical pair: {stem}")
        label_paths = [instance_map_path(raw, by_stem[key]) for key in (stem, reference)]
        if any(label_paths):
            if all(label_paths):
                label_maps = [unpack(cv2.imread(str(path), cv2.IMREAD_UNCHANGED)) for path in label_paths]
                if all(label is not None for label in label_maps) and np.array_equal(*label_maps):
                    continue
            # Identical RGB and foreground do not prove identical instance labels.
            exact.discard(stem)
            canonical.pop(stem)


    near = {stem: item for stem, item in near.items() if stem in by_stem and stem not in exact}
    edge = config["near_duplicates"]["thumbnail_long_edge"]
    retention = config["near_duplicate_retention"]
    if any(not 0 <= rate <= 1 for rate in retention.values()):
        raise ValueError("Near-duplicate retention rates must be between zero and one")
    retained_near, clusters, quotas = select_near(near, canonical, images, masks, by_stem, edge, retention)
    selected = by_stem.keys() - exact - (near.keys() - retained_near)
    processed_rows = [
        {**row, "image": str(images[stem].resolve()), "mask": str(masks[stem].resolve())}
        for stem, row in by_stem.items() if stem in selected
    ]
    for row in processed_rows:
        if row.get("instance_label_map"):
            row["instance_label_map"] = str(instance_map_path(raw, row).resolve())
    combined = session / NEAR_REVIEW / COMBINED_NEAR
    write_jsonl(combined, processed_rows)
    results.mkdir(parents=True, exist_ok=True)
    count_by_class = plot_distribution(combined, config["classes"], results)
    summary = {
        "session": session.name, "combined_index": str(combined.resolve()),
        "raw_pairs": len(rows), "exact_duplicates_excluded": len(exact),
        "exact_duplicate_references": canonical,
        "near_duplicate_candidates": len(near), "clusters": clusters,
        "foreground_retention_by_camera": quotas,
        "background_near_duplicates_retained": sum(set(by_stem[stem]["class_ids"]) == {0} for stem in retained_near),
        "near_duplicate_candidates_retained": len(retained_near),
        "near_duplicate_candidates_excluded": len(near) - len(retained_near),
        "unflagged_retained": len(selected) - len(retained_near),
        "processed_pairs": len(selected), "class_distribution": count_by_class,
    }
    previous_report.write_text(json.dumps(summary, indent=2) + "\n")
    audit(session, config, analysis_root)
    print(f"{session.name}: {len(exact)} exact excluded, "
          f"{len(retained_near)}/{len(near)} near candidates retained across {len(clusters)} clusters, "
          f"{len(selected)} indexed pairs", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--session", action="append", help="Session directory name. Repeat to select more than one.")
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    dataset = path.parent / Path(config.get("dataset_dir2") or config["dataset_dir"]).expanduser()
    analysis = path.parent / Path(config.get("analysis_dir", "../dataset_analysis")).expanduser()
    if args.session:
        if any(Path(name).name != name or name in (".", "..") for name in args.session):
            parser.error("--session must be a session directory name")
        sessions = [dataset / name for name in args.session]
        for session in sessions:
            if not (session / "raw_dataset").is_dir():
                parser.error(f"Missing raw dataset for {session.name}")
    else:
        sessions = sorted(session for session in dataset.glob("sessionID_*") if (session / "raw_dataset").is_dir())
    cv2.setNumThreads(1)
    for session in sessions:
        process(session, analysis, config)


if __name__ == "__main__":
    main()
