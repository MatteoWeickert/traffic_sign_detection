"""
Prepares the FinalData folder for EdgeImpulse object detection upload.
Processes all three data sources (GermanTSD, BelgiumTSD, senseBoxEyeData),
filters for the 3 target classes (give_way, stop, pedestrian_crossing),
converts images to JPG, and creates bounding_boxes.labels files.

Output structure (EdgeImpulse format):
  FinalData/
  ├── training/
  │   ├── bounding_boxes.labels
  │   └── *.jpg
  └── testing/
      ├── bounding_boxes.labels
      └── *.jpg

Split: 80% training, 20% testing (stratified by source).
"""

import json
import random
import shutil
from pathlib import Path
from PIL import Image

# --- Configuration ---
BASE_DIR = Path(__file__).parent.parent  # repo root (data folders are here)
FINAL_DIR = BASE_DIR / "FinalData"
TRAIN_RATIO = 0.80
RANDOM_SEED = 42

# Cropping configuration for small bounding boxes
# EdgeImpulse resizes to 96x96; bboxes < 2% (~1.9px) are flagged.
# We use ~8% threshold so signs remain detectable on the tiny model.
TARGET_RESIZE = 96
MIN_BBOX_PX_AFTER_RESIZE = 20  # ~20.8% of 96, ensures signs are large enough to detect

# Class mappings
GERMAN_CLASS_MAP = {
    13: "give_way",
    14: "stop",
    27: "pedestrian_crossing",
}

BELGIUM_CLASS_MAP = {
    31: "give_way",     # revtriangle (superclass 6)
    39: "stop",         # stop (superclass 7)
    151: "pedestrian_crossing",  # F49 (superclass 9)
}

SENSEBOX_CLASS_MAP = {
    "yield": "give_way",
    "stop": "stop",
    "pedestrian": "pedestrian_crossing",
}


def collect_german_tsd():
    """Parse GermanTSD annotations and return list of (src_path, jpg_name, bboxes, source)."""
    print("\n=== Collecting GermanTSD ===")
    src_dir = BASE_DIR / "GermanTSD"
    gt_file = src_dir / "gt.txt"
    if not gt_file.exists():
        print("  ERROR: gt.txt not found!")
        return []

    annotations = {}
    with open(gt_file, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(";")
            filename = parts[0]
            class_id = int(parts[5])
            if class_id not in GERMAN_CLASS_MAP:
                continue

            label = GERMAN_CLASS_MAP[class_id]
            bbox = {
                "label": label,
                "x": int(parts[1]),
                "y": int(parts[2]),
                "width": int(parts[3]) - int(parts[1]),
                "height": int(parts[4]) - int(parts[2]),
            }
            annotations.setdefault(filename, []).append(bbox)

    results = []
    for ppm_name, bboxes in sorted(annotations.items()):
        ppm_path = src_dir / ppm_name
        if not ppm_path.exists():
            print(f"  WARNING: {ppm_name} not found, skipping")
            continue
        jpg_name = "gtsdb_" + ppm_name.replace(".ppm", ".jpg")
        results.append((ppm_path, jpg_name, bboxes, "GermanTSD (GTSDB)"))

    print(f"  Found {len(results)} images with relevant traffic signs")
    return results


def collect_belgium_tsd():
    """Parse BelgiumTSD annotations and return list of (src_path, jpg_name, bboxes, source)."""
    print("\n=== Collecting BelgiumTSD ===")
    src_dir = BASE_DIR / "BelgiumTSD"

    annotations = {}
    for gt_filename in ["BTSD_training_GTclear.txt", "BTSD_testing_GTclear.txt"]:
        gt_file = src_dir / gt_filename
        if not gt_file.exists():
            print(f"  WARNING: {gt_filename} not found, skipping")
            continue
        with open(gt_file, "r") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                parts = line.split(";")
                image_path = parts[0]
                class_id = int(parts[5])
                if class_id not in BELGIUM_CLASS_MAP:
                    continue

                label = BELGIUM_CLASS_MAP[class_id]
                bbox = {
                    "label": label,
                    "x": int(round(float(parts[1]))),
                    "y": int(round(float(parts[2]))),
                    "width": int(round(float(parts[3]) - float(parts[1]))),
                    "height": int(round(float(parts[4]) - float(parts[2]))),
                }
                annotations.setdefault(image_path, []).append(bbox)

    results = []
    for img_rel_path, bboxes in sorted(annotations.items()):
        camera, img_file = img_rel_path.split("/")
        jpg_name = f"btsd_{camera}_{img_file}".replace(".jp2", ".jpg")

        jpg_src = src_dir / camera / img_file.replace(".jp2", ".jpg")
        jp2_src = src_dir / camera / img_file

        if jpg_src.exists():
            results.append((jpg_src, jpg_name, bboxes, "BelgiumTSD (BTSD)"))
        elif jp2_src.exists():
            results.append((jp2_src, jpg_name, bboxes, "BelgiumTSD (BTSD)"))
        else:
            print(f"  WARNING: {img_rel_path} not found, skipping")

    print(f"  Found {len(results)} images with relevant traffic signs")
    return results


def collect_sensebox_eye():
    """Parse senseBoxEyeData NDJSON and return list of (src_path, jpg_name, bboxes, source)."""
    print("\n=== Collecting senseBoxEyeData ===")
    src_dir = BASE_DIR / "senseBoxEyeData" / "merged"
    ndjson_file = src_dir / "senseBox_labels.ndjson"
    if not ndjson_file.exists():
        print("  ERROR: senseBox_labels.ndjson not found!")
        return []

    results = []
    with open(ndjson_file, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            data = json.loads(line)
            filename = data["data_row"]["external_id"]

            bboxes = []
            for project_data in data.get("projects", {}).values():
                for label_entry in project_data.get("labels", []):
                    for obj in label_entry.get("annotations", {}).get("objects", []):
                        obj_name = obj.get("name", "")
                        if obj_name not in SENSEBOX_CLASS_MAP:
                            continue
                        label = SENSEBOX_CLASS_MAP[obj_name]
                        bb = obj["bounding_box"]
                        bboxes.append({
                            "label": label,
                            "x": int(round(bb["left"])),
                            "y": int(round(bb["top"])),
                            "width": int(round(bb["width"])),
                            "height": int(round(bb["height"])),
                        })

            if not bboxes:
                continue

            src_img = src_dir / filename
            if not src_img.exists():
                print(f"  WARNING: {filename} not found, skipping")
                continue

            jpg_name = "sbe_" + filename
            results.append((src_img, jpg_name, bboxes, "senseBoxEye (self-collected)"))

    print(f"  Found {len(results)} images with relevant traffic signs")
    return results


def crop_if_needed(img, bboxes):
    """Crop image around signs if any bbox would be too small after resizing to TARGET_RESIZE.
    Returns the (possibly cropped) image and adjusted bounding boxes.
    """
    img_w, img_h = img.size

    # Prüfen, ob nach dem Resize auf 96x96 eine BBox zu klein wäre
    too_small = False
    for bb in bboxes:
        # Annahme: Das finale Resize quetscht das Bild auf 96x96 (ohne Letterboxing)
        resized_w = bb["width"] * TARGET_RESIZE / img_w
        resized_h = bb["height"] * TARGET_RESIZE / img_h
        if resized_w < MIN_BBOX_PX_AFTER_RESIZE or resized_h < MIN_BBOX_PX_AFTER_RESIZE:
            too_small = True
            break

    if not too_small:
        return img, bboxes

    # Umschließendes Rechteck aller Bounding Boxes
    x1 = min(bb["x"] for bb in bboxes)
    y1 = min(bb["y"] for bb in bboxes)
    x2 = max(bb["x"] + bb["width"] for bb in bboxes)
    y2 = max(bb["y"] + bb["height"] for bb in bboxes)

    signs_w = x2 - x1
    signs_h = y2 - y1
    center_x = (x1 + x2) / 2
    center_y = (y1 + y2) / 2

    # Maximaler Crop, damit das kleinste Schild noch groß genug bleibt
    min_bb_w = min(bb["width"] for bb in bboxes)
    min_bb_h = min(bb["height"] for bb in bboxes)
    max_crop_w = min_bb_w * TARGET_RESIZE / MIN_BBOX_PX_AFTER_RESIZE
    max_crop_h = min_bb_h * TARGET_RESIZE / MIN_BBOX_PX_AFTER_RESIZE

    # --- OPTIMIERUNG: Aspect Ratio & Padding Konflikt lösen ---
    
    # 1. Wir starten mit einer moderaten Padding-Wunschgröße (z.B. 1.5x statt 2.5x)
    ideal_w = signs_w * 1.5
    ideal_h = signs_h * 1.5

    # 2. Wir cappen das Padding auf den Maximal-Crop, damit die kleinen Schilder nicht wieder zu klein werden
    crop_w = min(ideal_w, max_crop_w)
    crop_h = min(ideal_h, max_crop_h)

    # 3. ABSOLUTES MINIMUM: Die Schilder müssen komplett reinpassen (Priorität über Mindestgröße!)
    # (Wenn signs_w > max_crop_w ist, haben wir ein "Unmögliches Szenario", 
    #  wir retten hier zumindest alle Schilder ins Bild)
    crop_w = max(crop_w, signs_w)
    crop_h = max(crop_h, signs_h)

    # 4. Aspekt-Ratio an Target anpassen (Da 96x96 Quadratisch ist, machen wir den Crop quadratisch)
    # So verhindern wir heftige Verzerrungen beim finalen Resize
    crop_size = max(crop_w, crop_h)
    
    # Sicherstellen, dass das Quadrat nicht größer als das Originalbild wird
    crop_size = min(crop_size, img_w, img_h)
    crop_w = crop_h = crop_size

    # Minimum an das Target anpassen
    crop_w = max(crop_w, TARGET_RESIZE)
    crop_h = max(crop_h, TARGET_RESIZE)

    # --- ENDE OPTIMIERUNG ---

    # Crop zentrieren
    left = int(center_x - crop_w / 2)
    top = int(center_y - crop_h / 2)

    # An den Bildrändern "anstoßen" (Clamping)
    left = max(0, min(left, img_w - int(crop_w)))
    top = max(0, min(top, img_h - int(crop_h)))

    # Crop durchführen
    img_cropped = img.crop((left, top, left + int(crop_w), top + int(crop_h)))

    # Bounding Boxes anpassen
    new_bboxes = []
    for bb in bboxes:
        nx1 = max(0, bb["x"] - left)
        ny1 = max(0, bb["y"] - top)
        nx2 = min(crop_w, bb["x"] + bb["width"] - left)
        ny2 = min(crop_h, bb["y"] + bb["height"] - top)
        
        # Nur behalten, wenn die BBox nach dem Crop noch existiert
        if nx2 > nx1 and ny2 > ny1:
            new_bboxes.append({
                "label": bb["label"],
                "x": nx1,
                "y": ny1,
                "width": nx2 - nx1,
                "height": ny2 - ny1,
            })

    return img_cropped, new_bboxes


def process_and_save_image(src_path, dst_path, bboxes):
    """Open image, crop if signs are too small, save as JPG, return updated bboxes."""
    img = Image.open(src_path)
    img, bboxes = crop_if_needed(img, bboxes)
    if img.mode != "RGB":
        img = img.convert("RGB")
    img.save(dst_path, "JPEG", quality=95)
    return bboxes


def main():
    print("=" * 60)
    print("Preparing FinalData for EdgeImpulse Upload")
    print("=" * 60)
    print(f"Source: {BASE_DIR}")
    print(f"Target: {FINAL_DIR}")
    print(f"Split:  {TRAIN_RATIO*100:.0f}% training / {(1-TRAIN_RATIO)*100:.0f}% testing")

    # Clean and create FinalData directory
    if FINAL_DIR.exists():
        print("\nFinalData already exists. Removing old data...")
        shutil.rmtree(FINAL_DIR)

    train_dir = FINAL_DIR / "training"
    test_dir = FINAL_DIR / "testing"
    train_dir.mkdir(parents=True)
    test_dir.mkdir(parents=True)

    # Collect all data
    all_items = []
    all_items += collect_german_tsd()
    all_items += collect_belgium_tsd()
    all_items += collect_sensebox_eye()

    print(f"\n=== Total: {len(all_items)} images collected ===")

    # Shuffle and split 80/20
    random.seed(RANDOM_SEED)
    random.shuffle(all_items)
    split_idx = int(len(all_items) * TRAIN_RATIO)
    train_items = all_items[:split_idx]
    test_items = all_items[split_idx:]

    print(f"  Training: {len(train_items)} images")
    print(f"  Testing:  {len(test_items)} images")

    # Process training set
    print("\n=== Saving training images ===")
    train_cropped = 0
    train_files = []
    for src_path, jpg_name, bboxes, source in train_items:
        updated_bboxes = process_and_save_image(src_path, train_dir / jpg_name, bboxes)
        if updated_bboxes is not bboxes:
            train_cropped += 1
        bboxes = updated_bboxes
        unique_labels = list(dict.fromkeys(bb["label"] for bb in bboxes))
        image_label = unique_labels[0] if len(unique_labels) == 1 else ", ".join(unique_labels)
        train_files.append({
            "path": jpg_name,
            "category": "training",
            "label": {"type": "label", "label": image_label},
            "metadata": {"source": source},
            "boundingBoxes": bboxes,
        })

    with open(train_dir / "info.labels", "w") as f:
        json.dump({"version": 1, "files": train_files}, f, separators=(",", ":"))

    # bounding_boxes.labels: {"version":1,"type":"bounding-box-labels","boundingBoxes":{filename:[bboxes],...}}
    bb_dict = {entry["path"]: entry["boundingBoxes"] for entry in train_files}
    with open(train_dir / "bounding_boxes.labels", "w") as f:
        json.dump({"version": 1, "type": "bounding-box-labels", "boundingBoxes": bb_dict}, f, separators=(",", ":"))
    print(f"  Saved {len(train_files)} images ({train_cropped} cropped due to small signs)")

    # Process testing set
    print("\n=== Saving testing images ===")
    test_cropped = 0
    test_files = []
    for src_path, jpg_name, bboxes, source in test_items:
        updated_bboxes = process_and_save_image(src_path, test_dir / jpg_name, bboxes)
        if updated_bboxes is not bboxes:
            test_cropped += 1
        bboxes = updated_bboxes
        unique_labels = list(dict.fromkeys(bb["label"] for bb in bboxes))
        image_label = unique_labels[0] if len(unique_labels) == 1 else ", ".join(unique_labels)
        test_files.append({
            "path": jpg_name,
            "category": "testing",
            "label": {"type": "label", "label": image_label},
            "metadata": {"source": source},
            "boundingBoxes": bboxes,
        })

    with open(test_dir / "info.labels", "w") as f:
        json.dump({"version": 1, "files": test_files}, f, separators=(",", ":"))

    bb_dict = {entry["path"]: entry["boundingBoxes"] for entry in test_files}
    with open(test_dir / "bounding_boxes.labels", "w") as f:
        json.dump({"version": 1, "type": "bounding-box-labels", "boundingBoxes": bb_dict}, f, separators=(",", ":"))
    print(f"  Saved {len(test_files)} images ({test_cropped} cropped due to small signs)")

    # Final summary
    print("\n" + "=" * 60)
    print("DONE! FinalData is ready for EdgeImpulse upload.")
    print("=" * 60)
    for split_name, items in [("training", train_files), ("testing", test_files)]:
        class_counts = {}
        source_counts = {}
        for entry in items:
            source_counts[entry["metadata"]["source"]] = source_counts.get(entry["metadata"]["source"], 0) + 1
            for bb in entry["boundingBoxes"]:
                class_counts[bb["label"]] = class_counts.get(bb["label"], 0) + 1
        print(f"\n  {split_name}: {len(items)} images, {sum(class_counts.values())} bounding boxes")
        print(f"    Classes: {class_counts}")
        print(f"    Sources: {source_counts}")


if __name__ == "__main__":
    main()
